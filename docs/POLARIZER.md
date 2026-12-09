# Polarizer control

The stage node discovers the ADS1115 and reads the PHS21 wiper through Linux IIO. It enables the fourth Sangaboard motor for manual motor jogs and calibration. Motion requires Sangaboard firmware with four-motor support.

## Wiring and automatic calibration

1. Connect the 28BYJ-48 to the fourth Sangaboard motor output. The PHS21 is mechanically coupled to the polarizer.
2. For a Raspberry Pi with an ADS1115, power the ADC module at 3.3 V, share ground with the Pi, and connect SDA and SCL to the Pi I²C bus. Connect PHS21 terminal 1 to ground, terminal 3 to 3.3 V, and terminal 2 (wiper) to ADS1115 AIN0. For an ADS1115 at address 0x48, enable I²C and add `dtoverlay=ads1115,cha_enable,cha_cfg=4,cha_gain=1` to the Pi boot configuration. After reboot, locate the ADS1115 under `/sys/bus/iio/devices/` and confirm that reading its `in_voltage0_raw` file responds to rotation. The IIO path must be readable inside the SCOPIO container. See the [Pi overlay reference](https://github.com/raspberrypi/firmware/blob/master/boot/overlays/README) and [PHS21 datasheet](https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Datasheet/PHS21.pdf).
3. Rebuild and restart the SCOPIO stack with `docker compose up -d --build` from `ros2_ws` and use the updated UI. **Read angle** should show raw ADC counts. With the continuous-rotation assembly, a fixed analyzer, clear field, and fixed exposure and gain, click **Auto-calibrate**.

The sweep fits the measured intensity to [Malus's law](https://openstax.org/books/university-physics-volume-3/pages/1-7-polarization) on a continuous part of the ADC travel. It requires two observed minima with a maximum between them. It assigns the first dark position **90°**, the maximum **135°**, and the second dark position **180°**, then returns to **90°**. This is the automatic calibration scale. One dark-to-dark cycle corresponds to 180° of physical rotation for ideal crossed polarizers and 90° on this scale. **Stop calibration** interrupts the sweep between motor bursts. XYZ moves are paused during calibration. The sweep is bounded by ten minutes and 400,000 motor steps.

The PHS21 rotates mechanically through 360°, with a specified electrical angle of 300° ±10°. Calibration may pass through the electrical gap. Both dark references and the bright maximum must be observed on the same continuous ADC arc. If a reference falls in the gap, use the manual calibration on a measurable arc. Subsequent angle commands stay within the fitted arc.

## View the calibration curve

The UI opens a live plot beside the controls during **Auto-calibrate** and **Find optical zero**. The left axis shows the same camera intensity used by the calibration. The right axis shows ADC voltage against the same elapsed time. Voltage uses the [Linux IIO channel scale and offset](https://raw.githubusercontent.com/torvalds/linux/master/Documentation/ABI/testing/sysfs-bus-iio). If the scale is unavailable, the right axis shows raw ADC counts. Breaks in the trace indicate a new continuous ADC segment.

Click **View calibration curve** to reopen the latest sweep. SCOPIO saves it after each measured sample, including partial traces from failed or stopped sweeps, to `ros2_ws/data/polarizer_calibration_curve.json` on the Pi. The file survives container rebuilds and reboots. The authenticated gateway exposes it through `POST /api/v1/service/polarizer/curve` with an empty JSON body.

## Teach 0°, 90°, and 180° from the UI

1. Click **Read angle**. Set **Motor steps** and use **Step −** or **Step +** to rotate the polarizer. Each click sends one signed jog. The default is 40 motor steps. The step controls work before angle calibration and can pass through the electrical gap.
2. Open **Manual calibration**. Use the motor jog buttons to line up the 0°, 90°, and 180° references in the same direction within a single continuous ADC arc. With a fixed analyzer, start at an extinction minimum, then use the adjacent maximum and the following minimum. You can also use physical angle marks.
3. Click **Set 0°**, **Set 90°**, or **Set 180°** at its corresponding position. Each capture shows the measured ADC count. The third valid capture activates angle control using two ADC intervals, with the first mark as 0°. Use **Go to angle** to move within this range.

The captures and the active calibration last for the current stage session. **Clear captures** lets you teach a fresh set of points while retaining the active calibration. Angle moves require valid feedback within the calibrated arc. If a motor jog takes you beyond it, use the step controls to return.

## Configure a two-point calibration

1. With the drive disconnected if necessary, set and measure two polarizer positions using a marked reference or protractor. Pick endpoints inside the smooth, monotonic part of the wiper travel, with margin before any sensor dead zone or mechanical limit. Check intermediate readings for monotonicity. Use the measured angular separation.
2. In [params.yaml](../ros2_ws/src/scopio_microscope/config/params.yaml), set `polarizer_adc_path: "auto"` to discover ADS1115 AIN0. Auto detection needs a single matching IIO input. If the Pi has multiple matching inputs or uses another ADC, set the explicit raw input path. Set `polarizer_start_counts` and `polarizer_end_counts` to the corresponding measured readings. The readings may increase or decrease. Set `polarizer_span_deg` to the measured positive separation and `polarizer_steps_per_deg` to the motor steps per degree at the polarizer, including the gear ratio and coupling. Use a positive sign when positive motor steps move toward the end count and a negative sign otherwise. Start near the middle of the arc and verify with a small jog. The motor scale sets the size of each correction. The measured ADC slope sets the reported degrees.
3. Rebuild and restart the SCOPIO stack with `docker compose up -d --build` from `ros2_ws`. Read the ADC angle and verify that ordinary XYZ jogs still work. On clean shutdown SCOPIO requests three-motor mode. If the process is terminated abruptly and firmware retains four-motor mode, power-cycle the controller before returning to a three-motor configuration.

SCOPIO defaults to ADC discovery. `docker compose logs scopio` shows the detected input or the discovery error. Reads check for the device again, so a change to its `iio:device` number needs no config edit. Before calibration, **Read angle** displays raw ADC counts. ROS reports `calibrated_deg` as NaN and the HTTP gateway returns it as `null`. Set `polarizer_adc_path: ""` to disable the service.

## Manual control and optical zero

Use the authenticated [gateway service endpoint](API.md) at `POST /api/v1/service/polarizer/control`. In ROS 2 the service is `/scopio/polarizer/control` with type `scopio_interfaces/srv/PolarizerControl`.

| Operation | Example JSON body | Result |
| --- | --- | --- |
| Read | `{"operation":"read"}` | Returns raw ADC counts, degrees from the calibration start, and the optical-relative angle when zeroed. |
| Jog | `{"operation":"jog","angle_deg":2}` | Moves relative to the current measured position. Use a negative angle to reverse. |
| Jog motor steps | `{"operation":"jog_steps","motor_steps":-40}` | Moves the fourth motor by a signed step count from 1 to 4096 in either direction. |
| Set reference | `{"operation":"set_reference","angle_deg":90}` | Captures the ADC and motor position for 0°, 90°, or 180°. The three valid captures activate the calibration. |
| Clear captures | `{"operation":"clear_references"}` | Clears the captured points for teaching a new calibration. |
| Find optical zero | `{"operation":"zero","start_deg":30,"end_deg":100}` | Sweeps a calibrated interval, refines its darkest point, and returns there. |
| Auto-calibrate | `{"operation":"calibrate"}` | Starts a background sweep. Query `calibration_status` until `calibrating` is false. Send `cancel_calibration` to stop it. |
| Move to angle | `{"operation":"move","angle_deg":180}` | Moves to 180° on the active calibration scale, if it lies inside the calibrated arc. |

For example, from a ROS 2 shell with the SCOPIO workspace sourced:

```sh
ros2 service call /scopio/polarizer/control scopio_interfaces/srv/PolarizerControl "{operation: read}"
ros2 service call /scopio/polarizer/control scopio_interfaces/srv/PolarizerControl "{operation: jog, angle_deg: 2.0}"
```

For a zero scan, use `?timeout=120`. Use the fixed analyzer and a clear field, hold illumination steady, and lock exposure and gain before scanning. Choose an increasing interval between 20° and 180° wide that brackets one extinction minimum. The scan compares the median of three fresh frames per position, using mean grayscale intensity in the central half of the frame in each dimension. A scan needs a detectable dip away from its endpoints. XYZ motion waits while the scan runs. Read the position after a failed scan, since the polarizer may have moved before the failure.

A configured two-point calibration needs a zero scan again after a restart. Automatic calibration and the three taught references set the angle scale for the running stage node. **Find optical zero** assigns 0° to the selected minimum and replaces the current reference. Angle moves stay within the calibrated range and stop on out-of-range feedback, a stalled reading, or a direction error.
