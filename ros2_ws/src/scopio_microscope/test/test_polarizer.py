import tempfile
import unittest
from pathlib import Path
from time import monotonic
from unittest.mock import Mock, patch

from scopio_microscope.polarizer import PolarizerCalibration, adc_input, read_adc_counts


class Ads1115DiscoveryTest(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        self.devices = Path(directory)
        # Windows cannot create directory names containing a colon.
        iio = Mock()
        iio.glob.side_effect = lambda pattern: self.devices.glob(pattern.removeprefix("iio:"))
        self.enterContext(patch("scopio_microscope.polarizer.IIO_DEVICES", iio))
        self.calibration = PolarizerCalibration("auto", 1000, 5000, 100.0, 10.0)

    def add_device(self, number, name, channel="in_voltage0_raw"):
        device = self.devices / f"device{number}"
        device.mkdir()
        (device / "name").write_text(name + "\n")
        (device / channel).write_text("3000\n")
        return device

    def test_finds_ain0_after_device_number_changes(self):
        self.add_device(0, "unrelated")
        self.add_device(1, "ads1115", "in_voltage0-voltage1_raw")
        adc = self.add_device(4, "ads1115")
        self.assertEqual(adc_input("auto"), adc / "in_voltage0_raw")
        self.assertEqual(self.calibration.read(), (3000, 50.0))
        renumbered = adc.rename(self.devices / "device7")
        self.assertEqual(adc_input("auto"), renumbered / "in_voltage0_raw")

    def test_missing_adc_then_legacy_name_appears(self):
        with self.assertRaisesRegex(RuntimeError, "AIN0 not found"):
            read_adc_counts("auto")
        self.add_device(2, "ads1015")
        self.assertEqual(read_adc_counts("auto"), 3000)

    def test_raw_counts_do_not_require_motor_calibration(self):
        self.add_device(0, "ads1115")
        with self.assertRaisesRegex(ValueError, "measured polarizer"):
            PolarizerCalibration("auto", 0, 0, 0.0, 0.0)
        self.assertEqual(read_adc_counts("auto"), 3000)

    def test_multiple_matching_inputs_require_an_explicit_path(self):
        self.add_device(1, "ads1115")
        self.add_device(2, "ads1015")
        with self.assertRaisesRegex(RuntimeError, "Multiple ADS1x15"):
            self.calibration.read()


class PolarizerTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.adc = Path(directory.name) / "raw"
        self.calibration = PolarizerCalibration(str(self.adc), 5000, 1000, 100.0, -10.0)
        self.steps = []
        self.angle = 50.0
        self.write_angle()

    def write_angle(self):
        self.adc.write_text(str(round(5000 - self.angle * 40)))

    def step(self, steps):
        self.steps.append(steps)
        self.angle -= steps / 10
        self.write_angle()

    def test_feedback_with_reversed_adc_and_motor(self):
        result = self.calibration.move(71, self.step, monotonic() + 2)
        self.assertAlmostEqual(result, 71, delta=0.35)
        self.assertTrue(all(-50 <= steps < 0 for steps in self.steps))

    def test_rejects_unsafe_targets_and_out_of_range_feedback(self):
        for target in (-1, 101, float("nan")):
            with self.assertRaises(ValueError):
                self.calibration.move(target, self.step, monotonic() + 2)
        self.angle = 101
        self.write_angle()
        with self.assertRaises(ValueError):
            self.calibration.move(50, self.step, monotonic() + 2)
        self.assertEqual(self.steps, [])

    def test_detects_stalled_and_reversed_feedback(self):
        with self.assertRaisesRegex(RuntimeError, "stalled"):
            self.calibration.move(80, self.steps.append, monotonic() + 2)
        self.assertEqual(self.steps, [-50, -50, -50])
        with self.assertRaisesRegex(RuntimeError, "wrong direction"):
            self.calibration.move(80, lambda steps: self.step(-steps), monotonic() + 2)

    def test_finds_and_returns_to_darkness(self):
        result = self.calibration.find_zero(
            20, 80, self.step, lambda _: 20 + (self.angle - 53.4) ** 2 / 10,
            monotonic() + 2)
        self.assertAlmostEqual(result, 53.4, delta=1)
        self.assertAlmostEqual(self.angle, result, delta=0.1)

    def test_flat_camera_image_does_not_set_zero(self):
        with self.assertRaisesRegex(RuntimeError, "contrast"):
            self.calibration.find_zero(20, 80, self.step, lambda _: 20, monotonic() + 2)
