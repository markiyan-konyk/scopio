import math
import unittest
from time import monotonic
from unittest.mock import patch

from scopio_microscope.polarizer_sweep import fit_optical_arc, sweep_optical_arc


def light(angle):
    return 18 + 145 * math.sin(math.radians(angle - 47)) ** 2


class OpticalCalibrationTest(unittest.TestCase):
    def test_labels_one_dark_then_bright_on_a_decreasing_adc_ramp(self):
        # This scan shows only one minimum. The calibrated direction runs backwards.
        samples = [(angle * 600, 24000 - 65 * angle, light(angle) + 0.2 * math.sin(angle))
                   for angle in range(2, 178, 5)]
        calibration, bright = fit_optical_arc("auto", samples)
        self.assertAlmostEqual(calibration.steps_per_deg, -600, delta=15)
        self.assertLess(calibration.start_counts, calibration.end_counts)
        for actual, expected in ((47, 90), (92, 45), (137, 0)):
            counts = 24000 - 65 * actual
            self.assertAlmostEqual(calibration.angle_for_counts(counts) - bright, expected, delta=1)

    def test_waits_for_dark_reference_after_bright_peak(self):
        samples = [(angle * 320, 1000 + 65 * angle, light(angle))
                   for angle in range(82, 212, 5)]
        self.assertIsNone(fit_optical_arc("auto", samples))

    def test_feedback_moves_to_bright_then_dark_reference(self):
        physical_angle = 252.0
        samples = [(angle * 100, 1000 + 65 * angle, light(angle))
                   for angle in range(82, 253, 5)]
        calibration, bright = fit_optical_arc("auto", samples)
        self.assertAlmostEqual(calibration.steps_per_deg, 100, delta=3)

        def step(steps):
            nonlocal physical_angle
            physical_angle += steps / 100

        with patch("scopio_microscope.polarizer.read_adc_counts",
                   lambda _: round(1000 + 65 * physical_angle)):
            for label, expected in ((0, 137), (90, 227)):
                calibration.move(label + bright, step, monotonic() + 2)
                self.assertAlmostEqual(physical_angle, expected, delta=1.5)

    def test_accepts_the_broad_bright_region_and_narrow_dip_seen_after_the_gap(self):
        # Approximate observed intensity from the smooth voltage ramp in the plot.
        levels = [76, 110, 114, 115, 114, 116, 117, 120, 126, 128, 125,
                  113, 91, 70, 47, 25, 8, 1, 0, 6, 27, 48, 72]
        samples = [(i * 500, 26000 - i * 850, level) for i, level in enumerate(levels)]
        calibration, bright = fit_optical_arc("auto", samples)
        self.assertAlmostEqual(calibration.angle_for_counts(samples[9][1]) - bright, 0, delta=10)
        self.assertAlmostEqual(calibration.angle_for_counts(samples[18][1]) - bright, 90, delta=10)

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
            calibration, bright = sweep_optical_arc(
                "auto", step, lambda _: light(angle), monotonic() + 5, on_sample=record)
        self.assertAlmostEqual(calibration.angle_for_counts(1000 + 65 * 137) - bright, 0, delta=3)
        self.assertAlmostEqual(calibration.angle_for_counts(1000 + 65 * 47) - bright, 90, delta=3)
        self.assertAlmostEqual(calibration.steps_per_deg, -100, delta=5)
        self.assertTrue(all(0 < steps <= 256 for steps in bursts))
        self.assertEqual(recorded[0], (0, True))
        self.assertTrue(any(segment_start for _, segment_start in recorded[1:]))
