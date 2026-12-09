"""Keep the latest polarizer calibration curve live and persist its samples."""

import json
from datetime import datetime, timezone
from math import isfinite
from pathlib import Path
from threading import Lock
from time import monotonic

from .polarizer import adc_voltage_scale


class PolarizerCurve:
    def __init__(self, path):
        self.path = Path(path)
        self._lock = Lock()
        self._started = 0.0
        self._scale = None
        self._storage_error = ""
        self._curve = {
            "state": "empty", "message": "No calibration curve has been recorded",
            "started_at": "", "samples": [],
        }
        try:
            saved = json.loads(self.path.read_text(encoding="utf-8"))
            self._load(saved)
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            self._storage_error = f"Could not read the saved calibration curve: {exc}"

    def _load(self, saved):
        if (saved["state"] not in ("running", "complete", "stopped", "failed", "interrupted")
                or not isinstance(saved["started_at"], str)
                or not isinstance(saved["message"], str)
                or not isinstance(saved["samples"], list)):
            raise ValueError("Unknown calibration curve format")
        for sample in saved["samples"]:
            if (not isfinite(sample["elapsed_s"]) or not isfinite(sample["intensity"])
                    or type(sample["motor_steps"]) is not int or type(sample["adc_counts"]) is not int
                    or not -2**31 <= sample["motor_steps"] < 2**31
                    or not -2**31 <= sample["adc_counts"] < 2**31
                    or type(sample["segment_start"]) is not bool
                    or (sample["adc_voltage_v"] is not None and not isfinite(sample["adc_voltage_v"]))):
                raise ValueError("Invalid calibration curve sample")
        if saved["state"] == "running":
            saved["state"] = "interrupted"
            saved["message"] = "Calibration was interrupted before completion"
        self._curve = saved

    def snapshot(self):
        with self._lock:
            return {**self._curve, "samples": list(self._curve["samples"]),
                    "storage_error": self._storage_error}

    def begin(self, adc_path, message):
        scale = adc_voltage_scale(adc_path)
        with self._lock:
            self._scale = scale
            self._started = monotonic()
            self._curve = {
                "state": "running", "message": message,
                "started_at": datetime.now(timezone.utc).isoformat(), "samples": [],
            }
            self._save()

    def add_sample(self, motor_steps, counts, intensity, segment_start=False):
        with self._lock:
            voltage = None
            if self._scale is not None:
                offset, volts_per_count = self._scale
                voltage = (counts + offset) * volts_per_count
            self._curve["samples"].append({
                "elapsed_s": round(monotonic() - self._started, 3),
                "motor_steps": motor_steps,
                "intensity": intensity,
                "adc_counts": counts,
                "adc_voltage_v": voltage,
                "segment_start": segment_start,
            })
            self._save()

    def finish(self, state, message):
        with self._lock:
            self._curve.update(state=state, message=message)
            self._save()

    def _save(self):
        temp = self.path.with_name(self.path.name + ".tmp")
        try:
            temp.write_text(json.dumps(self._curve, separators=(",", ":"), allow_nan=False), encoding="utf-8")
            temp.replace(self.path)
            self._storage_error = ""
        except (OSError, ValueError) as exc:
            self._storage_error = f"Could not save the calibration curve: {exc}"
