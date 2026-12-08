# Polarizer control

The stage node discovers the ADS1115 and reads the PHS21 wiper through Linux IIO. Once valid calibration is configured, the node enables the fourth Sangaboard motor to drive the polarizer and checks the angle after each short motor movement. Motion requires Sangaboard firmware with four-motor support.

## Wire and measure the calibrated arc

1. Connect the 28BYJ-48 to the fourth Sangaboard motor output. The PHS21 is mechanically coupled to the polarizer.
2. For a Raspberry Pi with an ADS1115, power the ADC module at 3.3 V, share ground with the Pi, and connect SDA and SCL to the Pi I²C bus. Connect PHS21 terminal 1 to ground, terminal 3 to 3.3 V, and terminal 2 (wiper) to ADS1115 AIN0. For an ADS1115 at address 0x48, enable I²C and add `dtoverlay=ads1115,cha_enable,cha_cfg=4,cha_gain=1` to the Pi boot configuration. After reboot, locate the ADS1115 under `/sys/bus/iio/devices/` and confirm that reading its `in_voltage0_raw` file responds to rotation. The IIO path must be readable inside the SCOPIO container. See the [Pi overlay reference](https://github.com/raspberrypi/firmware/blob/master/boot/overlays/README) and [PHS21 datasheet](https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Datasheet/PHS21.pdf).
3. With the drive disconnected if necessary, set and measure two polarizer positions using a marked reference or protractor. Pick endpoints inside the smooth, monotonic part of the wiper travel, with margin before any sensor dead zone or mechanical limit. Check intermediate readings for monotonicity. The PHS21 specifies a 300° ±10° electrical arc. Measure the installed mechanism's usable travel and use the actual angular separation.
4. In [params.yaml](../ros2_ws/src/scopio_microscope/config/params.yaml), set `polarizer_adc_path: "auto"` to discover ADS1115 AIN0. Auto detection needs a single matching IIO input. If the Pi has multiple matching inputs or uses another ADC, set the explicit raw input path. Set `polarizer_start_counts` and `polarizer_end_counts` to the corresponding measured readings. The readings may increase or decrease. Set `polarizer_span_deg` to the measured positive separation and `polarizer_steps_per_deg` to the motor steps per degree at the polarizer, including the gear ratio and coupling. Use a positive sign when positive motor steps move toward the end count and a negative sign otherwise. Start near the middle of the arc and verify with a small jog. The motor scale sets the size of each correction. The measured ADC slope sets the reported degrees.
5. Rebuild and restart the SCOPIO stack with `docker compose up -d --build` from `ros2_ws`. Read the ADC angle and verify that ordinary XYZ jogs still work. On clean shutdown SCOPIO requests three-motor mode. If the process is terminated abruptly and firmware retains four-motor mode, power-cycle the controller before returning to a three-motor configuration.

SCOPIO defaults to auto mode. `docker compose logs scopio` shows the detected input or the discovery error. Reads check for the device again, so a change to its `iio:device` number needs no config edit. Before calibration, **Read angle** displays raw ADC counts and motion is disabled. ROS reports `calibrated_deg` as NaN and the HTTP gateway returns it as `null`. Set `polarizer_adc_path: ""` to disable the service.

## Manual control and optical zero

Use the authenticated [gateway service endpoint](API.md) at `POST /api/v1/service/polarizer/control`. In ROS 2 the service is `/scopio/polarizer/control` with type `scopio_interfaces/srv/PolarizerControl`.

| Operation | Example JSON body | Result |
| --- | --- | --- |
| Read | `{"operation":"read"}` | Returns raw ADC counts, degrees from the calibration start, and the optical-relative angle when zeroed. |
| Jog | `{"operation":"jog","angle_deg":2}` | Moves relative to the current measured position. Use a negative angle to reverse. |
| Find optical zero | `{"operation":"zero","start_deg":30,"end_deg":100}` | Sweeps a calibrated interval, refines its darkest point, and returns there. |
| Move to angle | `{"operation":"move","angle_deg":45}` | Moves to 45° relative to the optical zero, if it lies inside the calibrated arc. |

For example, from a ROS 2 shell with the SCOPIO workspace sourced:

```sh
ros2 service call /scopio/polarizer/control scopio_interfaces/srv/PolarizerControl "{operation: read}"
ros2 service call /scopio/polarizer/control scopio_interfaces/srv/PolarizerControl "{operation: jog, angle_deg: 2.0}"
```

For a zero scan, use `?timeout=120`. Use the fixed analyzer and a clear field, hold illumination steady, and lock exposure and gain before scanning. Choose an increasing interval between 20° and 180° wide that brackets one extinction minimum. The scan compares the median of three fresh frames per position, using mean grayscale intensity in the central half of the frame in each dimension. A scan needs a detectable dip away from its endpoints. XYZ motion waits while the scan runs. Read the position after a failed scan, since the polarizer may have moved before the failure.

Two measured endpoints define the ADC-to-angle scale. The optical scan sets the zero offset for the running stage node. After a restart, run optical zero again. Motion stays within the calibrated range and stops on out-of-range feedback, a stalled reading, or a direction error.
