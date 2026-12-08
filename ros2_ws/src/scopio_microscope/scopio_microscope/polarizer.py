"""Feedback control of a polarizer within the calibrated potentiometer arc."""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from statistics import median
from time import monotonic


@dataclass(frozen=True)
class PolarizerCalibration:
    adc_path: str
    start_counts: int
    end_counts: int
    span_deg: float
    steps_per_deg: float

    def __post_init__(self):
        if (abs(self.end_counts - self.start_counts) < 100
                or not 0 < self.span_deg <= 300
                or not 1 <= abs(self.steps_per_deg) <= 1000):
            raise ValueError("Set measured polarizer counts, span and signed steps per degree")

    def read(self):
        counts = median(int(Path(self.adc_path).read_text()) for _ in range(3))
        angle = (counts - self.start_counts) * self.span_deg / (self.end_counts - self.start_counts)
        return counts, angle

    def check_target(self, angle):
        if not isfinite(angle) or not 0 <= angle <= self.span_deg:
            raise ValueError(f"Angle must be inside the calibrated arc [0, {self.span_deg}]")

    def move(self, target, step_motor, deadline):
        self.check_target(target)
        _, angle = self.read()
        stalled_steps = 0
        tolerance = max(0.35, 1 / abs(self.steps_per_deg),
                        2 * self.span_deg / abs(self.end_counts - self.start_counts))
        burst_limit = min(64, int(5 * abs(self.steps_per_deg)))
        self.check_target(angle)
        while abs(target - angle) > tolerance:
            if monotonic() >= deadline:
                raise RuntimeError("Polarizer move exceeded its time budget")
            delta = target - angle
            # Keep each open-loop burst short, then check the actual displacement.
            steps = int(delta * self.steps_per_deg)
            steps = max(-burst_limit, min(burst_limit, steps))
            step_motor(steps)
            _, measured = self.read()
            self.check_target(measured)
            progress = (measured - angle) * (1 if delta > 0 else -1)
            if progress < -tolerance:
                raise RuntimeError("Polarizer moved in the wrong direction. Check motor sign and ADC arc")
            noise = self.span_deg / abs(self.end_counts - self.start_counts)
            stalled_steps = 0 if progress > noise else stalled_steps + abs(steps)
            if stalled_steps >= 128:
                raise RuntimeError("Polarizer feedback stalled. Check the motor, coupling and ADC")
            angle = measured
        return angle

    def find_zero(self, start, end, step_motor, brightness, deadline):
        self.check_target(start)
        self.check_target(end)
        if not 20 <= end - start <= 180:
            raise ValueError("Select an increasing zero scan interval spanning 20 to 180 degrees")

        def sample(target):
            actual = self.move(target, step_motor, deadline)
            return brightness(deadline), actual

        intervals = round((end - start) / 5)
        coarse = [sample(start + (end - start) * i / intervals)
                  for i in range(intervals + 1)]
        best = min(range(len(coarse)), key=lambda i: coarse[i][0])
        if best in (0, len(coarse) - 1) or max(level for level, _ in coarse) - coarse[best][0] < 5:
            raise RuntimeError("Scan needs a bracketed intensity minimum with detectable contrast")
        low, high = coarse[best - 1][1], coarse[best + 1][1]
        fine = [sample(low + (high - low) * i / 8) for i in range(9)]
        return self.move(min(fine)[1], step_motor, deadline)
