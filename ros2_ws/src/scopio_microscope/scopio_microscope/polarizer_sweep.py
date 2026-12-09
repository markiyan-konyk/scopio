"""Calibrate the 90° and 180° dark references from a camera sweep."""

from math import atan2, hypot, pi
from time import monotonic

from .polarizer import PolarizerCalibration, read_adc_counts


FIRST_DARK_ANGLE_DEG = 90.0
SECOND_DARK_ANGLE_DEG = 180.0


def fit_optical_arc(adc_path, samples):
    """Find two observed minima and the intervening peak on one ADC arc."""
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
    # Scan slightly beyond one optical cycle to bracket both minima.
    for cycles in np.linspace(0.85, 1.75, 181):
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
    minima = [(first_peak + turn + 0.5) / cycles for turn in range(-1, 3)]
    interior_minima = [point for point in minima if 0.03 < point < 0.97]
    if len(interior_minima) < 2:
        return None
    first_dark, second_dark = interior_minima[:2]
    peak = (first_dark + second_dark) / 2

    # Require measured dark, bright, and dark samples near the fitted extrema.
    landmarks = (first_dark, peak, second_dark)
    nearest = [int(np.argmin(np.abs(position - point))) for point in landmarks]
    if any(abs(position[index] - point) > 0.05 for index, point in zip(nearest, landmarks)):
        return None
    first_level, peak_level, second_level = levels[nearest]
    if (max(first_level, second_level) > np.min(levels) + 0.2 * contrast
            or peak_level < np.max(levels) - 0.2 * contrast):
        return None

    span = (SECOND_DARK_ANGLE_DEG - FIRST_DARK_ANGLE_DEG) * cycles
    # Allow a few counts of readback noise at the measured ends.
    margin = 8 if count_span > 0 else -8
    degrees_per_count = span / count_span
    try:
        calibration = PolarizerCalibration(
            adc_path, int(counts[0]) - margin, int(counts[-1]) + margin,
            span + 2 * margin * degrees_per_count, step_span / span)
    except ValueError:
        return None
    return calibration, span * first_dark + margin * degrees_per_count


def sweep_optical_arc(adc_path, step_motor, brightness, deadline, on_sample=None):
    """Search for a fit while keeping bursts and total sweep travel bounded."""
    counts = read_adc_counts(adc_path)
    samples = [(0, counts, brightness(deadline))]
    if on_sample is not None:
        on_sample(*samples[0], segment_start=True)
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
        segment_start = abs(change) > 2400 or (direction and sign != direction)
        if segment_start:
            # Restart the sample series at a discontinuity. Never fit across the gap.
            samples.clear()
            direction = 0
            burst = 64
        else:
            direction = sign
            burst = max(16, min(256, round(burst * 300 / abs(change))))
        sample = (steps, counts, brightness(deadline))
        samples.append(sample)
        if on_sample is not None:
            on_sample(*sample, segment_start=bool(segment_start))
        result = fit_optical_arc(adc_path, samples)
        if result is not None:
            return result
    raise RuntimeError(
        "No dark–bright–dark sequence found on one ADC arc. Check the analyzer, exposure, and potentiometer gap")
