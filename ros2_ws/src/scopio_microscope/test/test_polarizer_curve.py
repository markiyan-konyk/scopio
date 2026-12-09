import json
import tempfile
import unittest
from pathlib import Path

from scopio_microscope.polarizer_curve import PolarizerCurve


class PolarizerCurveTest(unittest.TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.path = self.directory / "latest.json"
        self.channel = str(self.directory / "in_voltage0_raw")

    def test_samples_are_saved_live_and_reopen_after_stop(self):
        (self.directory / "in_voltage0_scale").write_text("0.125")
        (self.directory / "in_voltage_offset").write_text("-100")
        curve = PolarizerCurve(self.path)
        curve.begin(self.channel, "Scanning")
        curve.add_sample(0, 12100, 26.5, segment_start=True)
        curve.add_sample(512, 16100, 97.0)
        live = curve.snapshot()
        saved = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertEqual(saved["state"], "running")
        self.assertEqual(saved["samples"], live["samples"])
        self.assertEqual(saved["samples"][0]["adc_voltage_v"], 1.5)
        self.assertEqual(saved["samples"][1]["adc_voltage_v"], 2.0)
        self.assertTrue(saved["samples"][0]["segment_start"])
        self.assertEqual(saved["samples"][0]["intensity"], 26.5)
        self.assertEqual(PolarizerCurve(self.path).snapshot()["state"], "interrupted")
        curve.finish("stopped", "Stopped by operator")
        reopened = PolarizerCurve(self.path).snapshot()
        self.assertEqual(reopened["state"], "stopped")
        self.assertEqual(reopened["samples"], live["samples"])

    def test_keeps_raw_counts_when_iio_scale_is_unavailable(self):
        curve = PolarizerCurve(self.path)
        curve.begin(self.channel, "Scanning")
        curve.add_sample(0, 12000, 26.5)
        sample = PolarizerCurve(self.path).snapshot()["samples"][0]
        self.assertEqual(sample["adc_counts"], 12000)
        self.assertIsNone(sample["adc_voltage_v"])

    def test_reports_save_failure_while_keeping_live_values(self):
        curve = PolarizerCurve(self.directory / "missing" / "latest.json")
        curve.begin(self.channel, "Scanning")
        curve.add_sample(0, 12000, 26.5)
        self.assertIn("Could not save", curve.snapshot()["storage_error"])
        self.assertEqual(len(curve.snapshot()["samples"]), 1)

    def test_reports_corrupted_saved_data(self):
        self.path.write_text('{"state":"complete","samples":[{}]}')
        curve = PolarizerCurve(self.path)
        self.assertEqual(curve.snapshot()["state"], "empty")
        self.assertIn("Could not read", curve.snapshot()["storage_error"])
