"""Calibrate the bright 0° and dark 90° references from a camera sweep."""

from time import monotonic

from .polarizer import PolarizerCalibration, read_adc_counts


def _intensity_extrema(levels, prominence):
    """Yield peak/trough indices only after a meaningful reversal on both sides."""
    rising = None
    low = high = 0
    for index, value in enumerate(levels):
        if rising is None:
            if value < levels[low]:
                low = index
            if value > levels[high]:
                high = index
            if value - levels[low] >= prominence:
                rising, high = True, index
            elif levels[high] - value >= prominence:
                rising, low = False, index
        elif rising:
            if value > levels[high]:
                high = index
            elif levels[high] - value >= prominence:
                yield high, True
                rising, low = False, index
        elif value < levels[low]:
            low = index
        elif value - levels[low] >= prominence:
            yield low, False
            rising, high = True, index


def _extremum_position(position, levels, index, tolerance):
    # Center a broad extremum so its first nearly equal sample does not bias the scale.
    left = right = index
    value = levels[index]
    while left > 0 and abs(levels[left - 1] - value) <= tolerance:
        left -= 1
    while right + 1 < len(levels) and abs(levels[right + 1] - value) <= tolerance:
        right += 1
    return (position[left] + position[right]) / 2


def fit_optical_arc(adc_path, samples):
    """Find one adjacent bright and dark reference on a monotonic ADC arc."""
    import numpy as np

    if len(samples) < 16:
        return None
    steps, counts, levels = np.asarray(samples, dtype=float).T
    count_span = counts[-1] - counts[0]
    step_span = steps[-1] - steps[0]
    if abs(count_span) < 100 or step_span <= 0:
        return None
    position = (counts - counts[0]) / count_span
    # A jump or plateau through the electrical gap breaks the steps-to-ADC relation.
    if np.any(np.diff(position) <= 0) or np.max(np.abs(position - (steps - steps[0]) / step_span)) > 0.035:
        return None

    smoothed = levels.copy()
    smoothed[1:-1] = (levels[:-2] + 3 * levels[1:-1] + levels[2:]) / 5
    low, high = float(smoothed.min()), float(smoothed.max())
    contrast = high - low
    if contrast < 12:
        return None
    extrema = list(_intensity_extrema(smoothed, max(5, 0.12 * contrast)))
    spacing = np.diff(position)
    for (first, first_is_peak), (second, second_is_peak) in zip(extrema, extrema[1:]):
        if first_is_peak == second_is_peak or second - first < 5:
            continue
        bright, dark = (first, second) if first_is_peak else (second, first)
        if smoothed[bright] < high - 0.15 * contrast or smoothed[dark] > low + 0.15 * contrast:
            continue
        pair_span = position[second] - position[first]
        if max(spacing[first - 1], spacing[first], spacing[second - 1], spacing[second]) > 0.15 * pair_span:
            continue
        bright_point = _extremum_position(position, smoothed, bright, 0.01 * contrast)
        dark_point = _extremum_position(position, smoothed, dark, 0.01 * contrast)
        result = _calibrate_pair(adc_path, steps, counts, bright_point, dark_point)
        if result is not None:
            return result
    return None


def _calibrate_pair(adc_path, steps, counts, bright, dark):
    if bright == dark:
        return None
    span = 90 / abs(dark - bright)
    # Increasing reported angle always goes from the bright point towards the dark one.
    if dark < bright:
        steps, counts = steps[::-1], counts[::-1]
        bright = 1 - bright
    count_span = counts[-1] - counts[0]
    # Allow a few counts of readback noise at the measured ends.
    margin = 8 if count_span > 0 else -8
    degrees_per_count = span / count_span
    try:
        calibration = PolarizerCalibration(
            adc_path, int(counts[0]) - margin, int(counts[-1]) + margin,
            span + 2 * margin * degrees_per_count, (steps[-1] - steps[0]) / span)
    except ValueError:
        return None
    return calibration, span * bright + margin * degrees_per_count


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
        "No bright maximum and dark minimum found on one ADC arc. Check the analyzer, exposure, and potentiometer gap")
