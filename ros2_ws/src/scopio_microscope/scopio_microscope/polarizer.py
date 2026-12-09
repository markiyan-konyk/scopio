"""Feedback control of a polarizer within the calibrated potentiometer arc."""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from statistics import median
from time import monotonic


IIO_DEVICES = Path("/sys/bus/iio/devices")
REFERENCE_ANGLES = (0, 90, 180)


def find_ads1115_ain0():
    """Find the single-ended AIN0 exposed by the Linux ADS1x15 IIO driver."""
    matches = []
    for device in IIO_DEVICES.glob("iio:device*"):
        try:
            name = (device / "name").read_text().strip()
        except FileNotFoundError:
            continue
        channel = device / "in_voltage0_raw"
        # Some kernels expose both chips under the driver's ads1015 name.
        if name in ("ads1115", "ads1015") and channel.is_file():
            matches.append(channel)
    if not matches:
        raise RuntimeError("ADS1115 AIN0 not found. Check the Pi I2C overlay and IIO access")
    if len(matches) > 1:
        raise RuntimeError("Multiple ADS1x15 AIN0 inputs found. Set an explicit polarizer_adc_path")
    return matches[0]


def adc_input(adc_path):
    return find_ads1115_ain0() if adc_path == "auto" else Path(adc_path)


def read_adc_counts(adc_path):
    channel = adc_input(adc_path)
    return median(int(channel.read_text()) for _ in range(3))


def adc_voltage_scale(adc_path):
    """Return the IIO offset in counts and scale in volts per count."""
    def attribute(channel, name, default):
        specific = channel.with_name(channel.name.removesuffix("_raw") + "_" + name)
        shared = channel.with_name("in_voltage_" + name)
        for path in (specific, shared):
            try:
                return float(path.read_text())
            except FileNotFoundError:
                continue
        return default

    try:
        channel = adc_input(adc_path)
        if not channel.name.startswith("in_voltage") or not channel.name.endswith("_raw"):
            return None
        offset = attribute(channel, "offset", 0.0)
        millivolts = attribute(channel, "scale", 0.0)
        if isfinite(offset) and isfinite(millivolts) and millivolts > 0:
            return offset, millivolts / 1000
    except (OSError, RuntimeError, ValueError):
        pass
    return None


@dataclass(frozen=True)
class PolarizerCalibration:
    adc_path: str
    start_counts: int
    end_counts: int
    span_deg: float
    steps_per_deg: float
    mid_counts: int | None = None

    def __post_init__(self):
        if (abs(self.end_counts - self.start_counts) < 100
                or not 0 < self.span_deg <= 300
                or not 1 <= abs(self.steps_per_deg) <= 2000):
            raise ValueError("Set measured polarizer counts, span and signed steps per degree")
        if self.mid_counts is not None:
            low, high = sorted((self.start_counts, self.end_counts))
            if not low + 100 <= self.mid_counts <= high - 100:
                raise ValueError("ADC captures must change consistently through 0°, 90° and 180°. Stay within one ADC arc")

    @classmethod
    def from_references(cls, adc_path, references):
        (start, first_step), (middle, middle_step), (end, last_step) = (
            references[angle] for angle in REFERENCE_ANGLES)
        first_leg, second_leg = middle_step - first_step, last_step - middle_step
        if (first_leg * second_leg <= 0
                or abs(first_leg - second_leg) > 0.25 * max(abs(first_leg), abs(second_leg))):
            raise ValueError("Use motor jogs to capture two adjacent 90° intervals in the same direction")
        return cls(adc_path, start, end, 180.0, (last_step - first_step) / 180, middle)

    def angle_for_counts(self, counts):
        start, end = self.start_counts, self.end_counts
        if self.mid_counts is None:
            return (counts - start) * self.span_deg / (end - start)
        middle = self.mid_counts
        half_span = self.span_deg / 2
        if (counts - middle) * (end - start) <= 0:
            return (counts - start) * half_span / (middle - start)
        return half_span + (counts - middle) * half_span / (end - middle)

    def _degrees_per_count(self):
        if self.mid_counts is None:
            return self.span_deg / abs(self.end_counts - self.start_counts)
        return self.span_deg / (2 * min(abs(self.mid_counts - self.start_counts),
                                       abs(self.end_counts - self.mid_counts)))

    def read(self):
        counts = read_adc_counts(self.adc_path)
        return counts, self.angle_for_counts(counts)

    def has_feedback(self, angle):
        # Taught endpoints can fluctuate a couple of counts around their captured values.
        margin = 0 if self.mid_counts is None else 2 * self._degrees_per_count()
        return -margin <= angle <= self.span_deg + margin

    def check_target(self, angle):
        if not isfinite(angle) or not 0 <= angle <= self.span_deg:
            raise ValueError(f"Angle must be inside the calibrated arc [0, {self.span_deg}]")

    def move(self, target, step_motor, deadline):
        self.check_target(target)
        _, angle = self.read()
        stalled_steps = 0
        noise = self._degrees_per_count()
        tolerance = max(0.35, 1 / abs(self.steps_per_deg), 2 * noise)
        burst_limit = min(64, int(5 * abs(self.steps_per_deg)))
        stall_limit = max(128, 2 * abs(self.steps_per_deg))
        if not self.has_feedback(angle):
            raise ValueError("ADC reading is outside the calibrated arc. Use motor steps to return to it")
        while abs(target - angle) > tolerance:
            if monotonic() >= deadline:
                raise RuntimeError("Polarizer move exceeded its time budget")
            delta = target - angle
            # Keep each open-loop burst short, then check the actual displacement.
            steps = int(delta * self.steps_per_deg)
            steps = max(-burst_limit, min(burst_limit, steps))
            step_motor(steps)
            _, measured = self.read()
            if not self.has_feedback(measured):
                raise RuntimeError("ADC feedback left the calibrated arc")
            progress = (measured - angle) * (1 if delta > 0 else -1)
            if progress < -tolerance:
                raise RuntimeError("Polarizer moved in the wrong direction. Check motor sign and ADC arc")
            stalled_steps = 0 if progress > noise else stalled_steps + abs(steps)
            if stalled_steps >= stall_limit:
                raise RuntimeError("Polarizer feedback stalled. Check the motor, coupling and ADC")
            angle = measured
        return angle

    def find_zero(self, start, end, step_motor, brightness, deadline, on_sample=None):
        self.check_target(start)
        self.check_target(end)
        if not 20 <= end - start <= 180:
            raise ValueError("Select an increasing zero scan interval spanning 20 to 180 degrees")

        def sample(target):
            actual = self.move(target, step_motor, deadline)
            counts = read_adc_counts(self.adc_path) if on_sample is not None else None
            intensity = brightness(deadline)
            if on_sample is not None:
                on_sample(counts, intensity)
            return intensity, actual

        intervals = round((end - start) / 5)
        coarse = [sample(start + (end - start) * i / intervals)
                  for i in range(intervals + 1)]
        best = min(range(len(coarse)), key=lambda i: coarse[i][0])
        if best in (0, len(coarse) - 1) or max(level for level, _ in coarse) - coarse[best][0] < 5:
            raise RuntimeError("Scan needs a bracketed intensity minimum with detectable contrast")
        low, high = coarse[best - 1][1], coarse[best + 1][1]
        fine = [sample(low + (high - low) * i / 8) for i in range(9)]
        return self.move(min(fine)[1], step_motor, deadline)
