import csv
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from scopio_microscope.temperature_program import TemperatureProgram


class TemperatureProgramTest(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        self.program = TemperatureProgram(directory)
        self.clock = self.enterContext(patch(
            "scopio_microscope.temperature_program.time.monotonic", return_value=100))
        self.tc = Mock()
        self.reading = dict(units="C", temperature=19, setpoint=20, current=0.5,
                            voltage=1, output=True, faults=[])
        self.tc.status.return_value = self.reading
        self.tc.get_temperature_limits.return_value = (0, 50)
        self.tc.ramp_status.return_value = {"state": "idle"}
        self.addCleanup(self.program.stop, self.tc)

    def test_warm_hold_cool_records_and_finishes(self):
        self.program.start(self.tc, [
            {"kind": "warm", "target": 25, "rate": 2},
            {"kind": "hold", "target": 25, "duration_s": 5},
            {"kind": "cool", "target": 15, "rate": 1},
        ], "C")
        self.tc.ramp.assert_called_once_with(25, 2, start=20)
        self.tc.ramp_status.return_value = {"state": "done"}
        self.program.sample(self.tc, self.reading)
        self.tc.set_setpoint.assert_called_once_with(25)
        self.clock.return_value = 104
        self.program.sample(self.tc, self.reading)
        self.assertEqual(self.program.status()["step"], 2)
        self.clock.return_value = 105
        self.program.sample(self.tc, self.reading)
        self.tc.ramp.assert_called_with(15, 1, start=25)
        self.program.sample(self.tc, self.reading)
        self.assertEqual(self.program.state, "completed")
        self.tc.ramp_stop.assert_not_called()
        path = Path(self.program.directory, self.program.run_id + ".csv")
        with path.open(newline="", encoding="utf-8") as recording:
            rows = list(csv.DictReader(recording))
        self.assertEqual([row["kind"] for row in rows], ["warm", "warm", "hold", "hold", "cool"])
        self.assertEqual(rows[-1]["current_a"], "0.5")

    def test_rejects_invalid_later_steps_before_writing(self):
        with self.assertRaisesRegex(ValueError, "Step 2"):
            self.program.start(self.tc, [
                {"kind": "warm", "target": 25, "rate": 2},
                {"kind": "cool", "target": 30, "rate": 1},
            ], "C")
        self.tc.ramp.assert_not_called()
        self.assertEqual(list(self.program.directory.iterdir()), [])

    def test_fault_stops_a_run_and_preserves_the_recording(self):
        self.program.start(self.tc, [{"kind": "cool", "target": 15, "rate": 1}], "C")
        self.program.sample(self.tc, dict(self.reading, faults=["sensor_open"]))
        self.assertEqual(self.program.state, "failed")
        self.tc.ramp_stop.assert_called_once()
        self.assertTrue(next(self.program.directory.glob("*.csv")).is_file())

    def test_stop_does_not_start_next_step(self):
        self.program.start(self.tc, [
            {"kind": "hold", "target": 25, "duration_s": 5},
            {"kind": "cool", "target": 15, "rate": 1},
        ], "C")
        self.assertEqual(self.program.stop(self.tc)["state"], "stopped")
        self.tc.ramp.assert_not_called()
