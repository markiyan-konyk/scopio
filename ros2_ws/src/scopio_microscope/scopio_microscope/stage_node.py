"""stage_node - the Sangaboard XYZ stage, in open-loop steps (see ../README.md)."""

import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage

from scopio_interfaces.msg import Calibration, PolarizerSample, StagePosition
from scopio_interfaces.srv import MoveAbs, PolarizerControl, PolarizerCurve as PolarizerCurveService, StageJog
from scopio_interfaces.action import MoveStagePath, ScanRegion

from .polarizer import REFERENCE_ANGLES, PolarizerCalibration, adc_input, read_adc_counts
from .polarizer_curve import PolarizerCurve
from .polarizer_sweep import FIRST_DARK_ANGLE_DEG, sweep_optical_arc


# A v0.5 HAT talks over the header UART with no USB id, so auto-detection can never find it.
GPIO_UART_PORTS = ("/dev/serial0", "/dev/ttyAMA0", "/dev/ttyS0")

MAX_FAILURES = 3      # consecutive failed moves before the board is re-opened
MAX_POLARIZER_JOG_STEPS = 4096


def serial_ports():
    """Every serial port visible here: the diagnosis when the board is not found."""
    try:
        from serial.tools import list_ports
        found = [f"{p.device} [{p.vid:04x}:{p.pid:04x}] {p.description}"
                 if p.vid else f"{p.device} [no USB id] {p.description}"
                 for p in list_ports.comports()]
    except Exception as exc:
        found = [f"<pyserial unavailable: {type(exc).__name__}: {exc}>"]
    # comports() may not list the header UART, where a HAT lives, so check it directly.
    header = [p for p in GPIO_UART_PORTS if os.path.exists(p)]
    if header:
        found.append(f"GPIO header UART present: {header}")
    return found or ["(none visible to this process)"]


class StageNode(Node):
    def __init__(self):
        super().__init__("stage_node")
        self.declare_parameter("publish_rate", 5.0)
        self.declare_parameter("port", "")
        self.declare_parameter("reconnect_period", 10.0)
        self.declare_parameter("step_x", 40)
        self.declare_parameter("step_y", 40)
        self.declare_parameter("step_z", 40)
        self.declare_parameter("polarizer_adc_path", "auto")
        self.declare_parameter("polarizer_start_counts", 0)
        self.declare_parameter("polarizer_end_counts", 0)
        self.declare_parameter("polarizer_span_deg", 0.0)
        self.declare_parameter("polarizer_steps_per_deg", 0.0)
        self.declare_parameter("polarizer_curve_path", "polarizer_calibration_curve.json")

        # One lock for the session and the moves: never swap the board out mid-move.
        self._lock = threading.RLock()
        self.sb = None
        self._failures = 0                          # consecutive failed moves
        self.position = {"x": 0, "y": 0, "z": 0}   # open-loop, origin at startup
        self.steps_per_um = {"x": 1.0, "y": 1.0, "z": 1.0}  # from calibration topic
        self.polarizer = None
        self._polarizer_zero = None
        self._polarizer_motor_enabled = False
        self._polarizer_references = {}
        self._camera_frame_ready = threading.Condition()
        self._camera_frame = None
        self._polarizer_sweep_lock = threading.Lock()
        self._polarizer_sweep_stop = threading.Event()
        self._polarizer_sweep_thread = None
        self._polarizer_sweep_result = (True, "")
        self.polarizer_adc_path = self.get_parameter("polarizer_adc_path").value
        if self.polarizer_adc_path:
            try:
                self.polarizer = PolarizerCalibration(
                    self.polarizer_adc_path, self.get_parameter("polarizer_start_counts").value,
                    self.get_parameter("polarizer_end_counts").value,
                    self.get_parameter("polarizer_span_deg").value,
                    self.get_parameter("polarizer_steps_per_deg").value)
            except ValueError as exc:
                self.get_logger().info(f"Polarizer raw readback only: {exc}")
            if self.polarizer_adc_path == "auto":
                try:
                    channel = adc_input(self.polarizer_adc_path)
                except (OSError, RuntimeError) as exc:
                    self.get_logger().warning(f"Polarizer ADC discovery: {exc}")
                else:
                    self.get_logger().info(f"Polarizer ADC detected at {channel}")

        self._connect()
        # Retry, so a stage plugged in after launch comes up.
        period = max(2.0, float(self.get_parameter("reconnect_period").value))
        self.create_timer(period, self._retry_connect)

        self.pos_pub = self.create_publisher(StagePosition, "stage/position", 5)
        # Latched calibration: match the publisher's transient-local durability.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Calibration, "calibration", self._on_calibration, latched)

        rate = max(0.5, self.get_parameter("publish_rate").value)
        self.create_timer(1.0 / rate, self._publish_position)

        cb = ReentrantCallbackGroup()
        if self.polarizer_adc_path:
            self._polarizer_curve = PolarizerCurve(self.get_parameter("polarizer_curve_path").value)
            self.create_subscription(CompressedImage, "image/compressed", self._on_camera_frame, 1)
            self.create_service(PolarizerControl, "polarizer/control", self._on_polarizer,
                                callback_group=cb)
            self.create_service(PolarizerCurveService, "polarizer/curve", self._on_polarizer_curve,
                                callback_group=cb)
        self.create_service(StageJog, "stage/jog", self._on_jog, callback_group=cb)
        self.create_service(MoveAbs, "stage/move_abs", self._on_move_abs, callback_group=cb)
        self._move_server = ActionServer(
            self, MoveStagePath, "stage/move_path",
            execute_callback=self._execute_move_path,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda c: CancelResponse.ACCEPT,
            callback_group=cb)
        self._scan_server = ActionServer(
            self, ScanRegion, "scan_region",
            execute_callback=self._execute_scan_region,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda c: CancelResponse.ACCEPT,
            callback_group=cb)

    # ------------------------------------------------------------------ #
    def _connect(self):
        """Open the board: SANGABOARD_PORT env > `port` param > auto-detection > the header UARTs."""
        port = (os.environ.get("SANGABOARD_PORT")
                or self.get_parameter("port").value or "").strip()
        with self._lock:
            if self.sb is not None:
                return True
            attempts = []
            for candidate in ([port] if port else
                              [None] + [p for p in GPIO_UART_PORTS
                                        if os.path.exists(p)]):
                try:
                    from sangaboard import Sangaboard
                    self.sb = Sangaboard(candidate) if candidate else Sangaboard()
                    if self.polarizer:
                        self._enable_polarizer_motor()
                    opened = candidate or "<auto-detected>"
                    break
                except Exception as exc:
                    if self.sb is not None:
                        try:
                            self.sb.close()
                        except Exception as close_error:
                            self.get_logger().warning(f"Could not close Sangaboard: {close_error}")
                        finally:
                            self.sb = None
                    attempts.append(f"{candidate or '<auto-detection>'}: "
                                    f"{type(exc).__name__}: {exc}")
            else:
                self.get_logger().warning(
                    "Sangaboard unavailable; node runs, reports connected=false.\n"
                    + "".join(f"  tried  {a}\n" for a in attempts)
                    + f"  serial ports here: {serial_ports()}\n"
                    "  A v0.5 HAT on the 40-pin header is a UART device, not "
                    "USB: set SANGABOARD_PORT=/dev/serial0 in ros2_ws/.env, and "
                    "on the Pi enable the UART with the serial LOGIN CONSOLE "
                    "off (raspi-config > Interface Options > Serial Port), or "
                    "a getty holds the port and talks over you.",
                    throttle_duration_sec=60.0)
                return False
        self.get_logger().info(f"Sangaboard connected on {opened}.")
        return True

    def _retry_connect(self):
        if self.sb is None:
            self._connect()

    def _four_motor_position(self):
        try:
            position = tuple(int(value) for value in self.sb.query("p?").split())
        except ValueError as exc:
            raise RuntimeError("Invalid four-axis Sangaboard position reply") from exc
        if len(position) != 4:
            raise RuntimeError("Sangaboard firmware did not enable the fourth motor")
        return position

    def _enable_polarizer_motor(self):
        if self.sb is None:
            raise RuntimeError("Sangaboard unavailable")
        if self._polarizer_motor_enabled:
            return
        try:
            self.sb.query("n_motors 4")
            self._four_motor_position()
        except Exception:
            self._restore_three_motor_mode()
            raise
        self._polarizer_motor_enabled = True

    def _restore_three_motor_mode(self):
        self._polarizer_motor_enabled = False
        if self.sb is None:
            return
        try:
            self.sb.query("n_motors 3")
            if len(tuple(int(value) for value in self.sb.query("p?").split())) != 3:
                raise RuntimeError("Sangaboard did not restore three-motor mode")
        except Exception as exc:
            self.get_logger().error(f"Could not restore three-motor mode: {exc}")
            board, self.sb = self.sb, None
            self._polarizer_references.clear()
            try:
                board.close()
            except Exception as close_error:
                self.get_logger().warning(f"Could not close Sangaboard: {close_error}")

    def _move_four(self, dx, dy, dz, polarizer_steps):
        before = self._four_motor_position()
        self.sb.query(f"mr {dx} {dy} {dz} {polarizer_steps}")
        after = self._four_motor_position()
        expected = tuple(a + b for a, b in zip(before, (dx, dy, dz, polarizer_steps)))
        if after != expected:
            raise RuntimeError("Sangaboard did not confirm the requested four-axis move")

    def _step_polarizer(self, steps):
        try:
            self._move_four(0, 0, 0, steps)
        except Exception as exc:
            self._note_failure(exc)
            raise
        self._failures = 0
        time.sleep(0.05)  # Allow vibration and the ADC input to settle.

    def _jog_polarizer_steps(self, steps, deadline):
        if not 1 <= abs(steps) <= MAX_POLARIZER_JOG_STEPS:
            raise ValueError(f"Enter a signed jog between 1 and {MAX_POLARIZER_JOG_STEPS} motor steps")
        self._enable_polarizer_motor()
        while steps:
            if time.monotonic() >= deadline:
                raise RuntimeError("Motor jog exceeded its time budget")
            burst = max(-256, min(256, steps))
            self._step_polarizer(burst)
            steps -= burst

    def _set_polarizer_reference(self, angle):
        if angle not in REFERENCE_ANGLES:
            raise ValueError("Set a reference at 0°, 90°, or 180°")
        self._enable_polarizer_motor()
        motor_position = self._four_motor_position()[3]
        counts = read_adc_counts(self.polarizer_adc_path)
        references = {**self._polarizer_references, int(angle): (counts, motor_position)}
        if len(references) == len(REFERENCE_ANGLES):
            self.polarizer = PolarizerCalibration.from_references(self.polarizer_adc_path, references)
            self._polarizer_zero = 0.0
        self._polarizer_references = references
        message = "Manual calibration applied" if len(references) == len(REFERENCE_ANGLES) else f"Captured {int(angle)}°"
        return counts, message

    def _read_polarizer(self, response, counts=None):
        if counts is None:
            counts = read_adc_counts(self.polarizer_adc_path)
        response.adc_counts = counts
        response.calibrated_deg = float("nan")
        response.reference_angles_deg = sorted(self._polarizer_references)
        response.reference_adc_counts = [
            self._polarizer_references[angle][0] for angle in response.reference_angles_deg]
        if self.polarizer is None:
            return "Set the 0°, 90°, and 180° references or run Auto-calibrate"
        angle = self.polarizer.angle_for_counts(counts)
        if not self.polarizer.has_feedback(angle):
            return "ADC reading is outside the calibrated arc. Use motor steps to return to it"
        response.calibrated_deg = angle
        response.zeroed = self._polarizer_zero is not None
        if response.zeroed:
            response.angle_deg = angle - self._polarizer_zero
        return "ok"

    def _on_camera_frame(self, frame):
        with self._camera_frame_ready:
            self._camera_frame = (time.monotonic(), frame)
            self._camera_frame_ready.notify()

    def _polarizer_brightness(self, deadline):
        import cv2
        import numpy as np

        settled = time.monotonic() + 0.2
        frame_deadline = min(deadline, settled + 2.0)
        levels = []
        for _ in range(3):
            with self._camera_frame_ready:
                fresh = self._camera_frame_ready.wait_for(
                    lambda: self._camera_frame and self._camera_frame[0] > settled,
                    timeout=max(0, frame_deadline - time.monotonic()))
                if not fresh:
                    raise RuntimeError("Timed out waiting for fresh microscope camera frames")
                settled, frame = self._camera_frame
            image = cv2.imdecode(np.frombuffer(frame.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise RuntimeError("Could not decode microscope camera frame")
            height, width = image.shape
            levels.append(float(image[height // 4:height - height // 4,
                                      width // 4:width - width // 4].mean()))
        return float(np.median(levels))

    def _on_polarizer(self, request, response):
        operation = request.operation
        if operation in ("calibrate", "calibration_status", "cancel_calibration"):
            return self._manage_polarizer_sweep(operation, response)
        if operation == "read" and self._polarizer_sweep_active():
            self._manage_polarizer_sweep("calibration_status", response)
            if response.calibrating:
                return response
            response.success = False
        if not self._lock.acquire(blocking=False):
            response.message = "Stage or polarizer is busy"
            return response
        try:
            deadline = time.monotonic() + 90
            counts = None
            message = None
            if operation == "jog_steps":
                self._jog_polarizer_steps(request.motor_steps, deadline)
            elif operation == "set_reference":
                counts, message = self._set_polarizer_reference(request.angle_deg)
            elif operation == "clear_references":
                counts = read_adc_counts(self.polarizer_adc_path)
                self._polarizer_references.clear()
                message = "Reference captures cleared"
            elif operation in ("jog", "move", "zero"):
                if self.polarizer is None:
                    raise RuntimeError("Calibrate the polarizer before commanding an angle")
                self._enable_polarizer_motor()
                if operation == "jog":
                    _, current = self.polarizer.read()
                    self.polarizer.move(current + request.angle_deg, self._step_polarizer, deadline)
                elif operation == "move":
                    if self._polarizer_zero is None:
                        raise RuntimeError("Set a zero before commanding an absolute angle")
                    self.polarizer.move(self._polarizer_zero + request.angle_deg,
                                        self._step_polarizer, deadline)
                else:
                    self._polarizer_zero = self._find_polarizer_zero(request, deadline)
            elif operation != "read":
                raise ValueError("Unknown polarizer operation")
            status = self._read_polarizer(response, counts)
            response.message = message or status
            response.success = True
        except Exception as exc:
            response.message = str(exc)
        finally:
            self._lock.release()
        return response

    def _on_polarizer_curve(self, _request, response):
        curve = self._polarizer_curve.snapshot()
        response.state = curve["state"]
        response.message = curve["message"]
        response.started_at = curve["started_at"]
        response.storage_error = curve["storage_error"]
        response.samples = [
            PolarizerSample(
                elapsed_s=float(sample["elapsed_s"]), motor_steps=sample["motor_steps"],
                intensity=float(sample["intensity"]), adc_counts=sample["adc_counts"],
                adc_voltage_v=float("nan") if sample["adc_voltage_v"] is None else float(sample["adc_voltage_v"]),
                segment_start=sample["segment_start"],
            )
            for sample in curve["samples"]
        ]
        return response

    def _find_polarizer_zero(self, request, deadline):
        steps = 0

        def step(delta):
            nonlocal steps
            self._step_polarizer(delta)
            steps += delta

        def record(counts, intensity):
            self._polarizer_curve.add_sample(steps, counts, intensity)

        self._polarizer_curve.begin(self.polarizer_adc_path, "Scanning for optical zero")
        try:
            zero = self.polarizer.find_zero(
                request.start_deg, request.end_deg, step, self._polarizer_brightness,
                deadline, on_sample=record)
        except Exception as exc:
            self._polarizer_curve.finish("failed", str(exc))
            raise
        self._polarizer_curve.finish("complete", "Optical zero set")
        return zero

    def _manage_polarizer_sweep(self, operation, response):
        with self._polarizer_sweep_lock:
            active = self._polarizer_sweep_active()
            if operation == "calibrate":
                if not active:
                    self._polarizer_sweep_stop.clear()
                    self._polarizer_sweep_result = (True, "Looking for two dark positions with a bright maximum between")
                    self._polarizer_sweep_thread = threading.Thread(target=self._run_polarizer_sweep)
                    self._polarizer_sweep_thread.start()
                active = True
            elif operation == "cancel_calibration" and active:
                self._polarizer_sweep_stop.set()
                self._polarizer_sweep_result = (True, "Stopping calibration")
            response.calibrating = bool(active)
            response.success, response.message = self._polarizer_sweep_result
        return response

    def _polarizer_sweep_active(self):
        worker = self._polarizer_sweep_thread
        return worker is not None and worker.is_alive()

    def _run_polarizer_sweep(self):
        def step(steps):
            if self._polarizer_sweep_stop.is_set():
                raise RuntimeError("Polarizer calibration stopped")
            self._step_polarizer(steps)

        if not self._lock.acquire(blocking=False):
            with self._polarizer_sweep_lock:
                self._polarizer_sweep_result = (False, "Stage or polarizer is busy")
            return
        motor_was_enabled = self._polarizer_motor_enabled
        state = "failed"
        result = (False, "Polarizer calibration was interrupted")
        try:
            self._polarizer_curve.begin(self.polarizer_adc_path, "Scanning for optical calibration")
            self._enable_polarizer_motor()
            deadline = time.monotonic() + 600
            calibration, first_dark = sweep_optical_arc(
                self.polarizer_adc_path, step, self._polarizer_brightness, deadline,
                on_sample=self._polarizer_curve.add_sample)
            with self._polarizer_sweep_lock:
                self._polarizer_sweep_result = (True, "Returning to the first dark position (90°)")
            calibration.move(first_dark, step, deadline)
            if self._polarizer_sweep_stop.is_set():
                raise RuntimeError("Polarizer calibration stopped")
            self.polarizer = calibration
            self._polarizer_zero = first_dark - FIRST_DARK_ANGLE_DEG
            self._polarizer_references.clear()
            state = "complete"
            result = (True, "Calibrated both dark positions at 90° and 180°")
        except Exception as exc:
            if self._polarizer_sweep_stop.is_set():
                state = "stopped"
            result = (False, str(exc))
            if not motor_was_enabled and self._polarizer_motor_enabled:
                self._restore_three_motor_mode()
        finally:
            try:
                self._polarizer_curve.finish(state, result[1])
            finally:
                self._lock.release()
        with self._polarizer_sweep_lock:
            self._polarizer_sweep_result = result

    def _note_failure(self, exc):
        """Count a failed move; MAX_FAILURES in a row drop the board so the retry timer reopens it."""
        self._failures += 1
        if self._failures < MAX_FAILURES:
            return
        with self._lock:
            sb, self.sb = self.sb, None
            self._failures = 0
            self._polarizer_motor_enabled = False
            self._polarizer_references.clear()
        try:
            if sb is not None and hasattr(sb, "close"):
                sb.close()
        except Exception:
            pass
        self.get_logger().warning(
            f"Sangaboard dropped after {MAX_FAILURES} failed moves ({exc}); "
            "will reconnect. Position is kept: it is only valid if the board "
            "was not power-cycled meanwhile.")

    def _on_calibration(self, msg):
        self.steps_per_um = {"x": msg.steps_per_um_x or 1.0,
                             "y": msg.steps_per_um_y or 1.0,
                             "z": msg.steps_per_um_z or 1.0}

    def _publish_position(self):
        msg = StagePosition()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.connected = self.sb is not None
        msg.x = int(self.position["x"])
        msg.y = int(self.position["y"])
        msg.z = int(self.position["z"])
        msg.x_um = float(self.position["x"]) / self.steps_per_um["x"]
        msg.y_um = float(self.position["y"]) / self.steps_per_um["y"]
        msg.z_um = float(self.position["z"]) / self.steps_per_um["z"]
        self.pos_pub.publish(msg)

    # ------------------------------------------------------------------ #
    #  Services: relative jog + single absolute move
    # ------------------------------------------------------------------ #
    def _on_jog(self, request, response):
        try:
            self._move_rel(request.dx, request.dy, request.dz)
            response.success = True
            response.message = "ok"
        except Exception as e:
            response.success = False
            response.message = str(e)
        response.x = int(self.position["x"])
        response.y = int(self.position["y"])
        response.z = int(self.position["z"])
        return response

    def _on_move_abs(self, request, response):
        try:
            self._move_abs(request.x, request.y, request.z)
            response.success = True
            response.message = "ok"
        except Exception as e:
            response.success = False
            response.message = str(e)
        response.x = int(self.position["x"])
        response.y = int(self.position["y"])
        response.z = int(self.position["z"])
        return response

    def _move_rel(self, dx, dy, dz):
        """Move by a relative displacement (steps) and track absolute position."""
        if self._polarizer_sweep_active():
            raise RuntimeError("XYZ moves are paused during polarizer calibration")
        with self._lock:
            # Checked under the lock, so a retry-connect cannot swap the board in between.
            if self.sb is None:
                raise RuntimeError("Sangaboard unavailable")
            try:
                if self._polarizer_motor_enabled:
                    self._move_four(int(dx), int(dy), int(dz), 0)
                else:
                    self.sb.move_rel([int(dx), int(dy), int(dz)])
            except Exception as exc:
                self._note_failure(exc)
                raise
            self._failures = 0
            self.position["x"] += int(dx)
            self.position["y"] += int(dy)
            self.position["z"] += int(dz)

    def _move_abs(self, x, y, z):
        # Delta inside the lock: a jog landing between read and move would be lost for good (open-loop).
        if self._polarizer_sweep_active():
            raise RuntimeError("XYZ moves are paused during polarizer calibration")
        with self._lock:
            self._move_rel(x - self.position["x"], y - self.position["y"],
                           z - self.position["z"])

    # ------------------------------------------------------------------ #
    #  Action: move along a path of absolute targets
    # ------------------------------------------------------------------ #
    def _execute_move_path(self, goal_handle):
        req = goal_handle.request
        result = MoveStagePath.Result()
        reached = 0
        for i, pt in enumerate(req.points):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                result.points_reached = reached
                return result
            try:
                self._move_abs(pt.x, pt.y, pt.z)
            except Exception as e:
                self.get_logger().error(f"move_path failed at {i}: {e}")
                goal_handle.abort()
                result.success = False
                result.points_reached = reached
                return result
            reached += 1
            fb = MoveStagePath.Feedback()
            fb.current_index = i
            fb.x = self.position["x"]
            fb.y = self.position["y"]
            fb.z = self.position["z"]
            goal_handle.publish_feedback(fb)
            if req.settle_s > 0:
                time.sleep(req.settle_s)
        goal_handle.succeed()
        result.success = True
        result.points_reached = reached
        return result

    # ------------------------------------------------------------------ #
    #  Action: jump-scan a rectangular region (boustrophedon grid)
    # ------------------------------------------------------------------ #
    def _execute_scan_region(self, goal_handle):
        req = goal_handle.request
        result = ScanRegion.Result()
        step = max(1, req.step)
        xs = list(range(req.x_min, req.x_max + 1, step))
        ys = list(range(req.y_min, req.y_max + 1, step))
        visited = 0
        for j, y in enumerate(ys):
            row = xs if j % 2 == 0 else list(reversed(xs))   # snake to cut travel
            for x in row:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.frames_visited = visited
                    return result
                try:
                    self._move_abs(x, y, self.position["z"])
                except Exception as e:
                    self.get_logger().error(f"scan failed: {e}")
                    goal_handle.abort()
                    result.success = False
                    result.frames_visited = visited
                    return result
                if req.settle_s > 0:
                    time.sleep(req.settle_s)
                visited += 1
                fb = ScanRegion.Feedback()
                fb.frames_visited = visited
                fb.x = self.position["x"]
                fb.y = self.position["y"]
                goal_handle.publish_feedback(fb)
        goal_handle.succeed()
        result.success = True
        result.frames_visited = visited
        return result

    def destroy_node(self):
        self._polarizer_sweep_stop.set()
        if self._polarizer_sweep_thread is not None:
            self._polarizer_sweep_thread.join()
        try:
            if self.sb is not None and hasattr(self.sb, "close"):
                try:
                    if self._polarizer_motor_enabled:
                        self.sb.query("n_motors 3")
                finally:
                    self.sb.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StageNode()
    executor = MultiThreadedExecutor(num_threads=4) if node.polarizer_adc_path else MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
