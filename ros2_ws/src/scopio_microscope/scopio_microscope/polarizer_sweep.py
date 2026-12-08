"""Find a usable ADC arc, degree scale, and optical zero from a camera sweep."""

from math import atan2, hypot, pi
from time import monotonic

from .polarizer import PolarizerCalibration, read_adc_counts


def fit_optical_arc(adc_path, samples):
    """Fit Malus' law to one monotonic ADC segment in positive motor direction."""
    import numpy as np

    if len(samples) < 16:
        return None
    steps, counts, levels = np.asarray(samples, dtype=float).T
    count_span = counts[-1] - counts[0]
    step_span = steps[-1] - steps[0]
    contrast = float(np.ptp(levels))
    if abs(count_span) < 100 or step_span <= 0 or contrast < 6:
        return None
    position = (counts - counts[0]) / count_span
    # A jump or plateau through the electrical gap breaks the steps-to-ADC relation.
    if np.any(np.diff(position) <= 0) or np.max(np.abs(position - (steps - steps[0]) / step_span)) > 0.035:
        return None

    best = None
    # One optical cycle is 180°. Require at least 110° in the observed arc.
    for cycles in np.linspace(110 / 180, 1.4, 160):
        phase = 2 * pi * cycles * position
        basis = np.column_stack((np.ones_like(position), np.cos(phase), np.sin(phase)))
        offset, cosine, sine = np.linalg.lstsq(basis, levels, rcond=None)[0]
        residual = float(np.sqrt(np.mean((levels - basis @ [offset, cosine, sine]) ** 2)))
        if best is None or residual < best[0]:
            best = residual, cycles, cosine, sine

    residual, cycles, cosine, sine = best
    if residual > 0.08 * contrast or not 0.8 * contrast <= 2 * hypot(cosine, sine) <= 1.3 * contrast:
        return None
    first_peak = atan2(sine, cosine) / (2 * pi)
    peaks = [(first_peak + turn) / cycles for turn in range(-1, 3)]
    minima = [(first_peak + turn + 0.5) / cycles for turn in range(-1, 3)]
    interior_minima = [point for point in minima if 0.04 < point < 0.96]
    if not interior_minima or not any(0.04 < point < 0.96 for point in peaks):
        return None

    span = 180 * cycles
    # Allow a few counts of readback noise at the measured ends.
    margin = 8 if count_span > 0 else -8
    degrees_per_count = span / count_span
    try:
        calibration = PolarizerCalibration(
            adc_path, int(counts[0]) - margin, int(counts[-1]) + margin,
            span + 2 * margin * degrees_per_count, step_span / span)
    except ValueError:
        return None
    minimum = min(interior_minima, key=lambda point: abs(point - 0.5))
    return calibration, span * minimum + margin * degrees_per_count


def sweep_optical_arc(adc_path, step_motor, brightness, deadline):
    """Search for a fit while keeping bursts and total sweep travel bounded."""
    counts = read_adc_counts(adc_path)
    samples = [(0, counts, brightness(deadline))]
    steps = 0
    last_change = 0
    last_counts = counts
    direction = 0
    burst = 64
    while steps < 400_000 and monotonic() < deadline:
        burst = min(burst, 400_000 - steps)
        step_motor(burst)
        steps += burst
        counts = read_adc_counts(adc_path)
        delta = counts - last_counts
        if abs(delta) >= 3:
            last_change = steps
            last_counts = counts
        elif steps - last_change > 48_000:
            raise RuntimeError("ADC feedback stayed flat during the sweep. Check the pot and drive")
        change = counts - samples[-1][1]
        if abs(change) < 300:
            burst = min(256, 2 * burst)
            continue

        sign = 1 if change > 0 else -1
        if abs(change) > 2400 or (direction and sign != direction):
            # Restart the sample series at a discontinuity. Never fit across the gap.
            samples.clear()
            direction = 0
            burst = 64
        else:
            direction = sign
            burst = max(16, min(256, round(burst * 300 / abs(change))))
        samples.append((steps, counts, brightness(deadline)))
        result = fit_optical_arc(adc_path, samples)
        if result is not None:
            return result
    raise RuntimeError("No optical calibration found within the sweep limit. Check the analyzer and fixed exposure")
