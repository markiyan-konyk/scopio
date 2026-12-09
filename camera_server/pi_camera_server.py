#!/usr/bin/env python3
"""MJPEG stream and control server, the single owner of the Pi camera (see README.md)."""

import io
import os
import json
import time
import socketserver
import threading
from http import server
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Condition

import numpy as np
from libcamera import ColorSpace
from picamera2 import MappedArray, Picamera2
from picamera2.encoders import MJPEGEncoder
from picamera2.outputs import FileOutput

from flat_field import (
    BAYER_FORMATS,
    IMX219_BLACK_LEVEL,
    tables_from_imx219_raw,
    tuning_with_lens_shading,
)

# Loopback by default: this server has no auth, so it must never face the LAN.
HOST = os.environ.get("CAM_HOST", "127.0.0.1")
PORT = int(os.environ.get("CAM_PORT", 8081))
SIZE = (int(os.environ.get("CAM_W", 640)), int(os.environ.get("CAM_H", 480)))

picam2 = None
# Why the sensor is not open, and what libcamera last saw; both go in the 503 body.
camera_error = "camera not opened yet"
camera_list = []
_mode_lock = threading.RLock()      # set_mode also takes this lock inside the HTTP handler
_calibration_path = os.environ.get("CAM_CALIBRATION_PATH")
CALIBRATION_PATH = Path(_calibration_path) if _calibration_path else None

# The ISP scales the full-FOV detail mode down to this width; MJPEG of more will not keep up on a LAN.
DETAIL_MAX_W = int(os.environ.get("CAM_DETAIL_MAX_W", 1640))

# Last-commanded settings, echoed back by GET /controls (merged with live metadata).
state = {
    "framerate": 30.0, "exposure": 20000, "analogue_gain": 1.0,
    "red_gain": 2.4, "blue_gain": 2.5, "green_gain": 1.0, "colour_gain": 1.0,
    "contrast": 1.0, "saturation": 1.0, "brightness": 0.0, "sharpness": 1.0,
    # Which of the two sensor modes is running, and what it is delivering.
    "mode": os.environ.get("CAM_MODE", "detail"), "width": SIZE[0], "height": SIZE[1],
    "window": SIZE[0],   # sensor pixels across the frame; see pick_modes
}
# Filled in when the sensor opens, keyed by preset name.
available_modes = {}
_manual_white_balance = False

# Chroma is unreliable near black. Fade the correction across shadow levels
# instead of switching it on abruptly at a visible brightness threshold.
SHADOW_LUMA_LOW, SHADOW_LUMA_HIGH = 48, 96
_chroma_weight = np.clip(
    (np.arange(256) - SHADOW_LUMA_LOW) / (SHADOW_LUMA_HIGH - SHADOW_LUMA_LOW), 0, 1
)
_shadow_chroma = np.rint(
    128 + _chroma_weight[:, None] * (np.arange(256) - 128)
).astype(np.uint8)


def suppress_shadow_chroma(frame, size):
    """Reduce chroma in dark YUV420 blocks in place, leaving luma intact."""
    width, height = size
    luma = frame[:height, :width]
    peak = np.maximum(luma[::2, ::2], luma[::2, 1::2])
    np.maximum(peak, luma[1::2, ::2], out=peak)
    np.maximum(peak, luma[1::2, 1::2], out=peak)
    if peak.min() >= SHADOW_LUMA_HIGH:
        return

    for plane in chroma_planes(frame, size):
        plane[:] = _shadow_chroma[peak, plane]


def chroma_planes(frame, size):
    # The two YUV420 chroma planes have half the luma stride, including padding.
    width, height = size
    chroma = frame[height:].reshape(height, frame.shape[1] // 2)
    return chroma[:height // 2, :width // 2], chroma[height // 2:, :width // 2]


def blank_field_preview_rgb(frame, size):
    """Measure the median colour of a processed, full-range sYCC frame."""
    width, height = size
    y = frame[:height:8, :width:8].astype(float)
    cb, cr = (plane[::4, ::4].astype(float) - 128 for plane in chroma_planes(frame, size))
    if not 32 <= np.median(y) <= 235:
        raise ValueError("The processed blank field is too dark or bright to verify white balance")
    rgb = (y + 1.402 * cr, y - 0.344136 * cb - 0.714136 * cr, y + 1.772 * cb)
    return np.median(np.clip(rgb, 0, 255), axis=(1, 2))



def pick_modes(sensor_modes, max_detail_w=None):
    """Offer the detail and fast presets plus additional native sensor resolutions."""
    modes = [m for m in (sensor_modes or []) if m.get("size")]
    if not modes:
        return {}

    def area(size):
        return size[0] * size[1]

    def window(m):
        crop = m.get("crop_limits")
        return area(m["size"]) if not crop else crop[2] * crop[3]

    def fps(m):
        return float(m.get("fps") or 0.0)

    widest = max(window(m) for m in modes)
    full_fov = [m for m in modes if window(m) == widest]

    def spec(m, cap=None):
        w, h = m["size"]
        if cap and w > cap:                     # scale down, keep the aspect
            w, h = cap, max(1, round(h * cap / m["size"][0]))
        crop = m.get("crop_limits")
        return {"sensor": list(m["size"]), "size": [w, h], "fps": round(fps(m), 1),
                "full_fov": window(m) == widest,
                # um/px depends on window/size, not size alone: a crop keeps the scale.
                "window": [crop[2], crop[3]] if crop else [m["size"][0], m["size"][1]]}

    # Prefer the fastest full-field readout for the default preview.
    detail = max(full_fov, key=lambda m: (fps(m), area(m["size"])))
    fastest = max(modes, key=lambda m: (fps(m), -area(m["size"])))
    presets = {"detail": spec(detail, max_detail_w), "fast": spec(fastest)}
    # The camera configuration selects the sensor by output size.
    seen_sizes = {tuple(fastest["size"])}
    if presets["detail"]["size"] == presets["detail"]["sensor"]:
        seen_sizes.add(tuple(detail["size"]))
    for mode in sorted(modes, key=lambda m: (tuple(m["size"]), window(m), fps(m)), reverse=True):
        size = tuple(mode["size"])
        if size not in seen_sizes:
            width, height = size
            presets[f"{width}x{height}"] = spec(mode)
            seen_sizes.add(size)
    return presets


_warned_unsupported = set()


def _num(v):
    """Return float(v) if v is a real number, else None (skips NaN / None / bad)."""
    try:
        f = float(v)
        return f if f == f else None      # f != f is True only for NaN
    except (TypeError, ValueError):
        return None


def supported(controls):
    """Keep only the controls this sensor advertises; picamera2 rejects a whole request on one unknown key."""
    known = set(picam2.camera_controls) if picam2 is not None else set()
    dropped = set(controls) - known
    for name in sorted(dropped - _warned_unsupported):
        _warned_unsupported.add(name)
        print(f"Camera does not advertise {name!r}; ignoring it from now on "
              f"(monochrome sensor?)", flush=True)
    return {k: v for k, v in controls.items() if k in known}


def apply_controls(d):
    """Apply a partial dict of settings (framerate, exposure, gains, image controls)."""
    global _manual_white_balance
    c = {}
    fps = _num(d.get("framerate"))
    if fps:
        # The running mode's own ceiling: libcamera clamps silently, and state would then lie.
        ceiling = (available_modes.get(state["mode"], {}).get("fps") or 120.0)
        fps = max(1.0, min(float(ceiling), fps))
        dur = int(1_000_000 / fps)
        c["FrameDurationLimits"] = (dur, dur)
        state["framerate"] = fps
    exp = _num(d.get("exposure"))
    if exp:
        c["AeEnable"] = False
        c["ExposureTime"] = int(exp)
        state["exposure"] = int(exp)
    ag = _num(d.get("analogue_gain"))
    if ag:
        c["AeEnable"] = False
        c["AnalogueGain"] = ag
        state["analogue_gain"] = ag
    # Gains only if positive: a 0 is a half-filled request, not a black frame (same for `if x:` above).
    red, blue = _num(d.get("red_gain")), _num(d.get("blue_gain"))
    if red or blue:
        current = get_controls() if not _manual_white_balance and not (red and blue) else state
        r = red if red else current["red_gain"]
        b = blue if blue else current["blue_gain"]
        c["AwbEnable"] = False
        c["ColourGains"] = (r, b)
        state["red_gain"], state["blue_gain"] = r, b
    for key, ctrl in (("contrast", "Contrast"), ("saturation", "Saturation"),
                      ("brightness", "Brightness"), ("sharpness", "Sharpness")):
        val = _num(d.get(key))
        if val is not None:
            c[ctrl] = val
            state[key] = val
    # A frame cannot be shorter than its exposure (a sensor may stall on it): exposure wins, fps gives way.
    if "ExposureTime" in c or "FrameDurationLimits" in c:
        dur = int(1_000_000 / state["framerate"])
        if state["exposure"] > dur:
            dur = state["exposure"] + 500
            state["framerate"] = round(1_000_000 / dur, 2)
            print(f"exposure {state['exposure']} us does not fit the frame; "
                  f"frame rate lowered to {state['framerate']} fps", flush=True)
        c["FrameDurationLimits"] = (dur, dur)

    if c and picam2 is not None:
        picam2.set_controls(supported(c))
        if "ColourGains" in c and "ColourGains" in picam2.camera_controls:
            _manual_white_balance = True
    return get_controls()


def do_white_balance():
    """Lock the flat-field gains, or measure one-shot AWB on an uncalibrated camera."""
    global _manual_white_balance
    if "AwbEnable" not in picam2.camera_controls:
        return {"error": "this sensor has no auto white balance "
                         "(monochrome — there are no colour gains to measure)"}
    calibration = load_calibration()
    if calibration.get("tuning") is not None:
        # These gains compensate for normalization of the calibrated shading tables.
        r, b = float(calibration["red_gain"]), float(calibration["blue_gain"])
    else:
        picam2.set_controls({"AwbEnable": True})
        _manual_white_balance = False
        time.sleep(1.2)
        gains = picam2.capture_metadata().get("ColourGains")
        if not gains:
            return {"error": "no gains reported"}
        r, b = float(gains[0]), float(gains[1])
    picam2.set_controls({"AwbEnable": False, "ColourGains": (r, b)})
    _manual_white_balance = True
    state["red_gain"], state["blue_gain"] = r, b
    return {"red_gain": r, "blue_gain": b}


def capture_flat_field(cam, exposure, analogue_gain, *, auto_expose, exposure_budget):
    """Capture a raw reference while MJPEG recording is stopped."""
    cam.post_callback = None
    size = (3280, 2464)
    cam.configure(cam.create_still_configuration(
        main={"size": (640, 480), "format": "RGB888"},
        raw={"size": size, "format": "SBGGR10"},
        sensor={"output_size": size, "bit_depth": 10},
    ))
    raw = cam.camera_configuration()["raw"]
    if raw["format"] not in BAYER_FORMATS or raw["size"] != size:
        raise RuntimeError("The camera did not configure full-resolution unpacked Bayer10")

    if auto_expose:
        min_exposure, max_exposure, _ = cam.camera_controls["ExposureTime"]
        min_gain, max_gain, _ = cam.camera_controls["AnalogueGain"]
        max_exposure = max(min_exposure, min(max_exposure, exposure_budget))
        exposure = max(min_exposure, min(max_exposure, exposure))
        analogue_gain = min_gain

    # Raw samples bypass lens shading, white balance, and the JPEG processing.
    # Restart with each trial's controls to avoid reading a previous exposure.
    deadline = time.monotonic() + 15
    for _ in range(10 if auto_expose else 1):
        cam.set_controls({"AeEnable": False, "ExposureTime": exposure,
                          "AnalogueGain": analogue_gain})
        cam.start()
        try:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Timed out while auto-exposing the blank field")
            with cam.captured_request(flush=True, wait=remaining) as request:
                frame = request.make_array("raw").view("<u2")[:, :size[0]]
                if not auto_expose:
                    return tables_from_imx219_raw(frame, raw["format"]), {}
                metadata = request.get_metadata()
                measured_exposure = int(metadata["ExposureTime"])
                measured_gain = float(metadata["AnalogueGain"])
                if measured_exposure <= 0 or measured_gain <= 0:
                    raise RuntimeError("Camera reported an invalid calibration exposure")
                # Sample all four Bayer planes. Aim for 400 signal counts
                # after black subtraction, with headroom for flat-field gains.
                samples = [frame[y::8, x::8] for y in range(2) for x in range(2)]
                signal = np.percentile(samples, 99.9, axis=(1, 2)).max() - IMX219_BLACK_LEVEL
                if 380 <= signal <= 420:
                    return tables_from_imx219_raw(frame, raw["format"]), {
                        "exposure": measured_exposure, "analogue_gain": measured_gain,
                    }
        finally:
            cam.stop()

        next_budget = measured_exposure * measured_gain * 400 / max(signal, 1)
        next_exposure = int(np.clip(round(next_budget / min_gain), min_exposure, max_exposure))
        next_gain = float(np.clip(next_budget / next_exposure, min_gain, max_gain))
        if (next_exposure, next_gain) == (exposure, analogue_gain):
            break
        exposure, analogue_gain = next_exposure, next_gain
    raise ValueError("Could not auto-expose the blank field. Adjust the illumination or frame rate.")


def _configure(cam, name):
    """Configure `cam` for one of pick_modes()'s modes and start MJPEG recording."""
    if name not in available_modes:
        name = "detail"
    spec = available_modes[name]
    fps = spec["fps"] or state["framerate"]
    protect_shadows = (cam.camera_properties.get("Model") == "imx219"
                       and "ColourGains" in cam.camera_controls)
    pixel_format = "YUV420" if protect_shadows else "RGB888"
    colour_space = {"colour_space": ColorSpace.Sycc()} if protect_shadows else {}
    cam.configure(cam.create_video_configuration(
        sensor={"output_size": tuple(spec["sensor"])},
        main={"size": tuple(spec["size"]), "format": pixel_format},
        controls={"FrameRate": fps},
        **colour_space,
    ))
    size = cam.stream_configuration("main")["size"]
    cam.post_callback = None
    if protect_shadows:
        def correct_shadows(request):
            with MappedArray(request, "main") as mapped:
                suppress_shadow_chroma(mapped.array, size)

        cam.post_callback = correct_shadows
    cam.start_recording(MJPEGEncoder(), FileOutput(output))
    state.update(mode=name, width=size[0], height=size[1],
                 window=spec["window"][0], framerate=fps)
    print(f"Camera mode {name}: {size[0]}x{size[1]} @ {fps:g} fps "
          f"from sensor {spec['sensor'][0]}x{spec['sensor'][1]}"
          f"{'' if spec['full_fov'] else '  (CROPPED -- narrower field of view)'}",
          flush=True)


def load_calibration():
    if CALIBRATION_PATH is None:
        return {}
    try:
        with CALIBRATION_PATH.open(encoding="utf-8") as source:
            return json.load(source)
    except FileNotFoundError:
        return {}


def save_calibration(calibration):
    """Replace the existing calibration only after the new file is complete."""
    with NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=CALIBRATION_PATH.parent, delete=False
    ) as destination:
        temporary_path = Path(destination.name)
        try:
            json.dump(calibration, destination, allow_nan=False)
            destination.flush()
            os.fsync(destination.fileno())
            destination.close()
            temporary_path.replace(CALIBRATION_PATH)
        finally:
            destination.close()
            temporary_path.unlink(missing_ok=True)


def restore_camera(tuning, settings):
    """Reopen the camera with the specified tuning and verify the stream."""
    global picam2
    camera = Picamera2(tuning=tuning) if tuning is not None else Picamera2()
    try:
        _configure(camera, settings["mode"])
        picam2 = camera
        apply_controls(settings)
        with output.condition:
            previous_frame = output.frames
            if not output.condition.wait_for(
                lambda: output.frames > previous_frame, timeout=5.0
            ):
                raise RuntimeError("The camera did not resume streaming")
    except Exception:
        picam2 = None
        camera.close()
        raise


def refine_flat_field_gains(camera, gains):
    """Check the processed blank field and correct any residual global cast."""
    size = camera.stream_configuration("main")["size"]
    previous_callback = camera.post_callback
    camera.post_callback = None
    requested = np.array([gains["red_gain"], gains["blue_gain"]])
    deadline = time.monotonic() + 8
    try:
        for _ in range(8):
            camera.set_controls({"AwbEnable": False, "ColourGains": tuple(requested.tolist())})
            # Read a frame carrying the requested gains, after the control latency.
            while (remaining := deadline - time.monotonic()) > 0:
                with camera.captured_request(flush=True, wait=remaining) as request:
                    applied = request.get_metadata().get("ColourGains")
                    if applied is None or not np.allclose(applied, requested, rtol=0.01, atol=0.001):
                        continue
                    with MappedArray(request, "main") as mapped:
                        red, green, blue = blank_field_preview_rgb(mapped.array, size)
                    break
            else:
                raise RuntimeError("Timed out verifying white balance on the camera preview")

            channels = np.array([red, blue])
            if np.max(abs(channels - green)) <= max(3, 0.025 * green):
                r, b = requested.tolist()
                state.update(red_gain=r, blue_gain=b)
                return {"red_gain": r, "blue_gain": b}
            # The preview is gamma-encoded and has passed through the ISP colour
            # matrix. Use a damped update and measure again with the new gains.
            requested = np.clip(requested * (max(green, 1) / channels.clip(1)) ** 0.55,
                                0.1, 32.0)
    finally:
        camera.post_callback = previous_callback
    raise ValueError("Could not neutralize the blank field. Use steady, even white illumination.")


def calibrate_camera(*, auto_expose=False, exposure=None, analogue_gain=None):
    global picam2, camera_error, _manual_white_balance

    if CALIBRATION_PATH is None:
        return {"error": "Camera calibration storage is not configured"}
    if picam2.camera_properties.get("Model") != "imx219":
        return {"error": "Flat-field calibration requires an IMX219 sensor"}
    if not {"AwbEnable", "ColourGains"} <= picam2.camera_controls.keys():
        return {"error": "The camera does not support manual white balance"}
    if auto_expose and (exposure is not None or analogue_gain is not None):
        return {"error": "Choose automatic or manual exposure settings"}
    if exposure is not None and (type(exposure) is not int or not 1 <= exposure <= 1_000_000):
        return {"error": "Exposure must be a whole number from 1 to 1000000 microseconds"}
    if analogue_gain is not None and (
        type(analogue_gain) not in (int, float) or not 1 <= analogue_gain <= 16
    ):
        return {"error": "Analogue gain must be between 1 and 16"}

    previous = load_calibration()
    base_tuning = Picamera2.load_tuning_file(
        "imx219.json", dir="/usr/share/libcamera/ipa/rpi/vc4"
    )
    settings = get_controls()
    previous_settings = dict(settings)
    if _manual_white_balance:
        previous_settings.update(red_gain=state["red_gain"], blue_gain=state["blue_gain"])
    else:
        del previous_settings["red_gain"], previous_settings["blue_gain"]
    camera = picam2
    picam2 = None

    try:
        try:
            camera.stop_recording()
            (tables, gains), auto_settings = capture_flat_field(
                camera, exposure if exposure is not None else settings["exposure"],
                analogue_gain if analogue_gain is not None else settings["analogue_gain"],
                auto_expose=auto_expose, exposure_budget=int(1_000_000 / settings["framerate"]),
            )
            tuning = tuning_with_lens_shading(base_tuning, *tables)
        finally:
            camera.close()

        manual_settings = {key: value for key, value in (
            ("exposure", exposure), ("analogue_gain", analogue_gain)
        ) if value is not None}
        restore_camera(tuning, {**settings, **manual_settings, **auto_settings, **gains})
        gains = refine_flat_field_gains(picam2, gains)
        save_calibration({"tuning": tuning, **gains})
        return {**gains, **auto_settings}
    except Exception as exc:
        try:
            if picam2 is not None:
                camera, picam2 = picam2, None
                camera.close()
            _manual_white_balance = False
            restore_camera(previous.get("tuning"), previous_settings)
        except Exception as recovery_error:
            camera_error = f"Calibration failed: {exc}. Recovery failed: {recovery_error}"
            threading.Thread(target=open_camera_forever, daemon=True, name="camera-recovery").start()
            raise RuntimeError(camera_error) from recovery_error
        return {"error": str(exc)}


def set_mode(name):
    """Switch sensor mode. Returns the new controls, or {'error': ...}."""
    if name not in available_modes:
        return {"error": f"mode must be one of {sorted(available_modes)}"}
    with _mode_lock:
        if picam2 is None:
            return {"error": camera_error or "camera not open"}
        if name == state["mode"]:
            return get_controls()
        previous = state["mode"]
        gains = ({key: state[key] for key in ("red_gain", "blue_gain")}
                 if _manual_white_balance else {})
        picam2.stop_recording()
        try:
            _configure(picam2, name)
        except Exception as exc:
            # The sensor is stopped here: restore the old mode, never leave it dark.
            print(f"mode {name} failed ({exc}); restoring {previous}", flush=True)
            _configure(picam2, previous)
            apply_controls(gains)
            return {"error": f"could not switch to {name}: {exc}; "
                             f"still in {previous}"}
        apply_controls(gains)
    return get_controls()


def get_controls():
    """Commanded settings merged with live metadata; `frames` tells a frozen viewer from a stopped encoder."""
    out = dict(state)
    out["modes"] = available_modes
    out["frames"] = output.frames
    out["frame_age_s"] = (round(time.monotonic() - output.at, 2)
                          if output.at else None)
    try:
        md = picam2.capture_metadata() if picam2 is not None else {}
        if "ExposureTime" in md:
            out["exposure"] = int(md["ExposureTime"])
        if "AnalogueGain" in md:
            out["analogue_gain"] = round(float(md["AnalogueGain"]), 3)
        if md.get("ColourGains"):
            out["red_gain"] = round(float(md["ColourGains"][0]), 3)
            out["blue_gain"] = round(float(md["ColourGains"][1]), 3)
    except Exception:
        pass
    return out


def unavailable():
    """503 body while the sensor is not open; a non-200 keeps the gateway's camera_ok false."""
    return {"error": camera_error, "cameras": camera_list,
            "diagnosis": diagnose(camera_list)}


class StreamingOutput(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.frames = 0          # total encoded; reported by GET /controls
        self.at = 0.0            # monotonic time of the newest frame
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.frames += 1
            self.at = time.monotonic()
            self.condition.notify_all()


output = StreamingOutput()


class Handler(server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _guard(self, fn):
        """Answer 500 with the error instead of dropping the connection."""
        try:
            fn()
        except Exception as exc:
            try:
                self._json({"error": f"{type(exc).__name__}: {exc}"}, 500)
            except Exception:
                pass

    def _reply(self, obj, error_code):
        """200 with obj, or error_code when the handler refused ({'error': ...})."""
        self._json(obj, error_code if isinstance(obj, dict) and "error" in obj
                   else 200)

    def do_GET(self):
        # send_error() already ends the headers; ending them again appends stray bytes.
        if self.path not in ("/", "/stream.mjpg", "/controls", "/focus"):
            self.send_error(404)
        elif self.path == "/controls":
            if not _mode_lock.acquire(blocking=False):
                self._json({"error": "Another camera operation is running"}, 409)
                return
            try:
                if picam2 is None:
                    self._json(unavailable(), 503)
                else:
                    self._guard(lambda: self._json(get_controls()))
            finally:
                _mode_lock.release()
        elif picam2 is None:
            self._json(unavailable(), 503)
        elif self.path == "/focus":
            self._json({"metric": len(output.frame or b"")})
        else:
            self._stream()

    def do_POST(self):
        if self.path not in ("/controls", "/white_balance", "/mode", "/calibrate"):
            self.send_error(404)
            return
        n = int(self.headers.get("Content-Length", 0) or 0)
        raw = self.rfile.read(n) if n else b"{}"
        try:
            d = json.loads(raw or b"{}")
        except ValueError:
            d = {}
        if not _mode_lock.acquire(blocking=False):
            self._json({"error": "Another camera operation is running"}, 409)
            return
        try:
            if picam2 is None:
                self._json(unavailable(), 503)
            elif self.path == "/controls":
                self._guard(lambda: self._json(apply_controls(d)))
            elif self.path == "/mode":
                self._guard(lambda: self._reply(set_mode(str(d.get("mode", ""))), 400))
            elif self.path == "/calibrate":
                if not isinstance(d, dict) or type(d.get("auto_expose", False)) is not bool:
                    self._json({"error": "auto_expose must be a boolean"}, 400)
                else:
                    self._guard(lambda: self._reply(
                        calibrate_camera(auto_expose=d.get("auto_expose", False),
                                         exposure=d.get("exposure"),
                                         analogue_gain=d.get("analogue_gain")), 409
                    ))
            else:
                self._guard(lambda: self._reply(do_white_balance(), 409))
        finally:
            _mode_lock.release()

    def _stream(self):
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
        self.end_headers()
        try:
            while True:
                with output.condition:
                    # Bounded wait: end the response if the encoder stops, rather than hang the client.
                    if not output.condition.wait(timeout=10.0):
                        return
                    frame = output.frame
                if frame:
                    self.wfile.write(b"--FRAME\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass


class StreamingServer(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def enumerate_cameras():
    """What libcamera can see now; [] means the sensor is not visible to this process."""
    try:
        return Picamera2.global_camera_info()
    except Exception as exc:                       # libcamera itself failed to load
        return [{"error": f"{type(exc).__name__}: {exc}"}]


def diagnose(camera_list):
    """One line naming the problem: libcamera broken, no sensor, or sensor held elsewhere."""
    if camera_list and isinstance(camera_list[0], dict) and "error" in camera_list[0]:
        return ("libcamera itself failed to load -- the container's libcamera "
                "does not match the host kernel's camera stack; use the systemd "
                "fallback (camera_server/install_systemd.sh).")
    if not camera_list:
        return ("libcamera loaded but sees NO sensor -- nothing is holding it, "
                "it is not there. Check the ribbon at BOTH ends, then the host "
                "with the camera service stopped: "
                "`docker compose stop camera && rpicam-hello --list-cameras`.")
    return ("libcamera SEES the sensor but could not open it -- something else "
            "already has it. Exactly one owner is allowed: this service, the "
            "scopio-camera systemd unit (`systemctl status scopio-camera`), or "
            "a stray rpicam-hello -- never two.")


def open_camera_forever():
    """Open the sensor and start recording, retrying in the background until it works."""
    global picam2, camera_error, camera_list, available_modes
    delay = 2.0
    while True:
        cam = None
        try:
            calibration = load_calibration()
            tuning = calibration.get("tuning")
            cam = Picamera2(tuning=tuning) if tuning is not None else Picamera2()
            available_modes = pick_modes(cam.sensor_modes, DETAIL_MAX_W)
            if not available_modes:
                raise RuntimeError("sensor advertises no usable modes")
            _configure(cam, state["mode"])
            with _mode_lock:
                picam2 = cam
                try:
                    if calibration:
                        apply_controls({
                            "red_gain": calibration["red_gain"],
                            "blue_gain": calibration["blue_gain"],
                        })
                except Exception:
                    picam2 = None
                    raise
            camera_error, camera_list = None, []
            print(f"Modes offered: {available_modes}", flush=True)
            # What this sensor offers: answers "why did that control not take", and mono vs colour.
            print(f"Controls advertised: {sorted(cam.camera_controls)}", flush=True)
            if "AwbEnable" not in cam.camera_controls:
                print("  NOTE: no AwbEnable/ColourGains -- monochrome sensor. "
                      "Colour gains and /white_balance do nothing on this camera.",
                      flush=True)
            return
        except Exception as exc:
            if cam is not None:
                try:
                    cam.close()
                except Exception:
                    pass
            seen = enumerate_cameras()
            camera_error = f"{type(exc).__name__}: {exc}"
            camera_list = seen
            print(f"Camera unavailable ({camera_error})\n"
                  f"  libcamera sees: {seen}\n"
                  f"  {diagnose(seen)}\n"
                  f"  retrying in {delay:.0f}s", flush=True)
            time.sleep(delay)
            delay = min(delay * 2, 30.0)


def main():
    # Serve first, open the sensor second: a camera fault must be reportable over HTTP.
    threading.Thread(target=open_camera_forever, daemon=True,
                     name="camera-open").start()
    print(f"SCOPIO Pi camera server on http://{HOST}:{PORT} "
          f"(stream /stream.mjpg, controls /controls) {SIZE[0]}x{SIZE[1]}",
          flush=True)
    try:
        StreamingServer((HOST, PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if picam2 is not None:
            picam2.stop_recording()


if __name__ == "__main__":
    main()
