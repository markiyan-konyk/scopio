"""Execute and record a temperature program from the node's serialized poll loop."""

import csv
import math
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4


class TemperatureProgram:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.state = "idle"
        self.error = ""
        self.run_id = None
        self.index = 0
        self.steps = []
        self.file = None

    @property
    def running(self):
        return self.state == "running"

    def status(self):
        return {"state": self.state, "error": self.error, "run_id": self.run_id,
                "step": self.index + 1 if self.steps else None,
                "steps": len(self.steps)}

    def start(self, tc, steps, units):
        if self.running:
            raise ValueError("A temperature program is already running")
        if not isinstance(steps, list) or not 1 <= len(steps) <= 100:
            raise ValueError("Provide between 1 and 100 steps")
        if tc.ramp_status()["state"] == "ramping":
            raise ValueError("Stop the manual ramp before starting a program")
        reading = tc.status()
        self._check_reading(reading, units)
        low, high = tc.get_temperature_limits()
        previous = reading["setpoint"]
        validated = []
        for index, step in enumerate(steps, 1):
            kind = step.get("kind") if isinstance(step, dict) else None
            if kind not in ("warm", "cool", "hold"):
                raise ValueError(f"Step {index}: choose warm, cool, or hold")
            field = "duration_s" if kind == "hold" else "rate"
            target, amount = (step.get("target"), step.get(field))
            if any(type(value) not in (int, float) or not -math.inf < value < math.inf
                   for value in (target, amount)):
                raise ValueError(f"Step {index}: target and {field} must be finite numbers")
            if not low <= target <= high or amount <= 0:
                raise ValueError(f"Step {index}: target must be within {low}..{high} and {field} positive")
            if (kind == "warm" and target <= previous) or (kind == "cool" and target >= previous):
                raise ValueError(f"Step {index}: {kind} target has the wrong direction from {previous}")
            validated.append((kind, target, amount))
            previous = target

        self.directory.mkdir(parents=True, exist_ok=True)
        run_id = uuid4().hex
        self.file = (self.directory / f"{run_id}.csv").open("x", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.run_id, self.steps, self.index = run_id, validated, 0
        self.state, self.error, self.units = "running", "", units
        self.started = time.monotonic()
        try:
            self.writer.writerow(("utc", "elapsed_s", "step", "kind", "temperature",
                                  "setpoint", "units", "current_a", "voltage_v", "faults"))
            self._record(reading)
            self._begin(tc, reading["setpoint"])
        except Exception as exc:
            self.finish(tc, "failed", str(exc))
        return self.status()

    @staticmethod
    def _check_reading(reading, units):
        if units not in ("C", "K", "F") or reading["units"] != units:
            raise ValueError("Program units must match the controller's temperature units")
        if not reading["output"] or reading["faults"]:
            raise ValueError("Controller output must be enabled and fault-free")
        if not all(math.isfinite(reading[key]) for key in ("temperature", "setpoint")):
            raise ValueError("Controller returned an invalid temperature or setpoint")

    def _begin(self, tc, start):
        kind, target, amount = self.steps[self.index]
        if kind == "hold":
            tc.set_setpoint(target)
            self.deadline = time.monotonic() + amount
        else:
            tc.ramp(target, amount, start=start)

    def _record(self, reading):
        self.writer.writerow((datetime.now(timezone.utc).isoformat(),
                              round(time.monotonic() - self.started, 3),
                              self.index + 1, self.steps[self.index][0],
                              reading["temperature"], reading["setpoint"], reading["units"],
                              reading["current"], reading["voltage"], " ".join(reading["faults"])))
        self.file.flush()

    def sample(self, tc, reading):
        try:
            self._record(reading)
            self._check_reading(reading, self.units)
            kind, target, _ = self.steps[self.index]
            if kind == "hold":
                if time.monotonic() < self.deadline:
                    return
            else:
                ramp = tc.ramp_status()
                if ramp["state"] == "ramping":
                    return
                if ramp["state"] != "done":
                    raise RuntimeError(ramp.get("error") or "Ramp interrupted")
            if self.index + 1 == len(self.steps):
                self.finish(tc, "completed")
            else:
                self.index += 1
                self._begin(tc, target)
        except Exception as exc:
            self.finish(tc, "failed", str(exc))

    def stop(self, tc):
        if self.running:
            self.finish(tc, "stopped")
        return self.status()

    def finish(self, tc, state, error=""):
        try:
            if state != "completed" and tc is not None:
                tc.ramp_stop()
        except Exception as exc:
            state, error = "failed", f"{error} Ramp stop failed: {exc}".strip()
        try:
            self.file.close()
        except OSError as exc:
            state, error = "failed", f"{error} Recording close failed: {exc}".strip()
        self.state, self.error = state, error
        self.file = None
