import math
import unittest
from time import monotonic
from unittest.mock import patch

from scopio_microscope.polarizer_sweep import FIRST_DARK_ANGLE_DEG, fit_optical_arc, sweep_optical_arc


def light(angle):
    return 18 + 145 * math.sin(math.radians(angle - 47)) ** 2


class OpticalCalibrationTest(unittest.TestCase):
    def test_labels_dark_bright_dark_with_reversed_adc_and_worm_drive(self):
        samples = [(angle * 600, 24000 - 65 * angle, light(angle) + math.sin(angle))
                   for angle in range(0, 251, 5)]
        calibration, first_dark = fit_optical_arc("auto", samples)
        self.assertAlmostEqual(calibration.steps_per_deg, 1200, delta=15)
        self.assertAlmostEqual(first_dark, 23.5, delta=1)
        self.assertGreater(calibration.start_counts, calibration.end_counts)
        origin = first_dark - 90
        for actual, expected in ((47, 90), (137, 135), (227, 180)):
            counts = 24000 - 65 * actual
            self.assertAlmostEqual(calibration.angle_for_counts(counts) - origin, expected, delta=1)

    def test_waits_for_second_minimum(self):
        samples = [(angle * 320, 1000 + 65 * angle, light(angle))
                   for angle in range(0, 216, 5)]
        self.assertIsNone(fit_optical_arc("auto", samples))

    def test_feedback_moves_to_both_dark_references(self):
        physical_angle = 250.0
        samples = [(angle * 100, 1000 + 65 * angle, light(angle))
                   for angle in range(0, 251, 5)]
        calibration, first_dark = fit_optical_arc("auto", samples)
        offset = first_dark - FIRST_DARK_ANGLE_DEG

        def step(steps):
            nonlocal physical_angle
            physical_angle += steps / 100

        with patch("scopio_microscope.polarizer.read_adc_counts",
                   lambda _: round(1000 + 65 * physical_angle)):
            for label, expected in ((90, 47), (180, 227)):
                calibration.move(label + offset, step, monotonic() + 2)
                self.assertAlmostEqual(physical_angle, expected, delta=1.5)

    def test_rejects_missing_peak_in_an_under_sampled_trace(self):
        angles = [angle for angle in range(0, 251, 5) if not 120 <= angle <= 155]
        samples = [(angle * 320, 1000 + 65 * angle, light(angle)) for angle in angles]
        self.assertIsNone(fit_optical_arc("auto", samples))

    def test_rejects_dark_flat_field_and_a_broken_sensor_arc(self):
        flat = [(angle * 320, 1000 + 65 * angle, 20) for angle in range(0, 251, 5)]
        self.assertIsNone(fit_optical_arc("auto", flat))
        gap = [(angle * 320, 1000 + 65 * angle + (7000 if angle >= 90 else 0), light(angle))
               for angle in range(0, 251, 5)]
        self.assertIsNone(fit_optical_arc("auto", gap))

    def test_skips_potentiometer_dead_zone_and_resumes_sampling(self):
        angle = 290.0
        bursts = []
        recorded = []

        def step(steps):
            nonlocal angle
            bursts.append(steps)
            angle = (angle + steps / 100) % 360

        def counts(_path):
            return round(1000 + 65 * min(300, angle))

        def record(steps, raw, intensity, segment_start):
            self.assertEqual(raw, counts("auto"))
            self.assertAlmostEqual(intensity, light(angle))
            recorded.append((steps, segment_start))

        with patch("scopio_microscope.polarizer_sweep.read_adc_counts", counts):
            calibration, first_dark = sweep_optical_arc(
                "auto", step, lambda _: light(angle), monotonic() + 5, on_sample=record)
        expected_first_dark = (1000 + 65 * 47 - calibration.start_counts) / 130
        self.assertAlmostEqual(first_dark, expected_first_dark, delta=1.5)
        self.assertAlmostEqual(calibration.steps_per_deg, 200, delta=5)
        self.assertTrue(all(0 < steps <= 256 for steps in bursts))
        self.assertEqual(recorded[0], (0, True))
        self.assertTrue(any(segment_start for _, segment_start in recorded[1:]))
