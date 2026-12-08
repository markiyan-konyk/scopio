import math
import unittest
from time import monotonic
from unittest.mock import patch

from scopio_microscope.polarizer_sweep import fit_optical_arc, sweep_optical_arc


def light(angle):
    return 18 + 145 * math.sin(math.radians(angle - 47)) ** 2


class OpticalCalibrationTest(unittest.TestCase):
    def test_calibrates_reversed_adc_with_worm_drive(self):
        samples = [(angle * 320, 24000 - 65 * angle, light(angle) + math.sin(angle))
                   for angle in range(0, 176, 5)]
        calibration, zero = fit_optical_arc("auto", samples)
        self.assertAlmostEqual(calibration.steps_per_deg, 320, delta=5)
        self.assertAlmostEqual(zero, 47, delta=1)
        self.assertGreater(calibration.start_counts, calibration.end_counts)

    def test_rejects_dark_flat_field_and_a_broken_sensor_arc(self):
        flat = [(angle * 320, 1000 + 65 * angle, 20) for angle in range(0, 176, 5)]
        self.assertIsNone(fit_optical_arc("auto", flat))
        gap = [(angle * 320, 1000 + 65 * angle + (7000 if angle >= 90 else 0), light(angle))
               for angle in range(0, 176, 5)]
        self.assertIsNone(fit_optical_arc("auto", gap))

    def test_skips_potentiometer_dead_zone_and_resumes_sampling(self):
        angle = 290.0
        bursts = []

        def step(steps):
            nonlocal angle
            bursts.append(steps)
            angle = (angle + steps / 100) % 360

        def counts(_path):
            return round(1000 + 65 * min(300, angle))

        with patch("scopio_microscope.polarizer_sweep.read_adc_counts", counts):
            calibration, zero = sweep_optical_arc("auto", step, lambda _: light(angle), monotonic() + 5)
        expected_zero = (1000 + 65 * 47 - calibration.start_counts) / 65
        self.assertAlmostEqual(zero, expected_zero, delta=1.5)
        self.assertAlmostEqual(calibration.steps_per_deg, 100, delta=3)
        self.assertTrue(all(0 < steps <= 256 for steps in bursts))
