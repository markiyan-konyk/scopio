from copy import deepcopy

import numpy as np


BAYER_FORMATS = ("SBGGR10", "SGBRG10", "SGRBG10", "SRGGB10")
IMX219_BLACK_LEVEL = 64
IMX219_TO_ISP_SCALE = 1 << (16 - 10)


def lens_shading_tables(red, green_red, green_blue, blue):
    """Return ISP shading tables and white balance from Bayer signal grids."""
    channels = np.asarray((red, green_red, green_blue, blue), dtype=float)
    if channels.shape != (4, 12, 16):
        raise ValueError("Expected four 12 × 16 Bayer signal grids")
    if not np.isfinite(channels).all() or np.any(channels <= 0):
        raise ValueError("The blank field has invalid or insufficient signal")
    red, green_red, green_blue, blue = channels
    green = (green_red + green_blue) / 2
    luminance = green.max() / green
    # ALSC multiplies the chroma tables by the luminance table. Normalize
    # each resultant shading table to a minimum gain of one, as the ISP does.
    red_gain = green.max() / red.max()
    blue_gain = green.max() / blue.max()
    tables = (
        luminance.ravel().tolist(),
        (green / red / red_gain).ravel().tolist(),
        (green / blue / blue_gain).ravel().tolist(),
    )
    return tables, {"red_gain": float(red_gain), "blue_gain": float(blue_gain)}


def tuning_with_lens_shading(tuning, luminance, red, blue, *, black_levels):
    """Return vc4 tuning with the measured lens shading and black levels."""
    tables = []
    for table in (luminance, red, blue):
        values = np.asarray(table, dtype=float)
        if values.shape != (192,) or not np.isfinite(values).all() or np.any(values <= 0):
            raise ValueError("Expected 192 finite, positive gains per shading table")
        tables.append(values.tolist())
    luminance, red, blue = tables

    updated = deepcopy(tuning)
    algorithms = {key: config for block in updated.get("algorithms", [])
                  for key, config in block.items()}
    if "rpi.alsc" not in algorithms:
        raise ValueError("Base camera tuning has no rpi.alsc block")
    shading = algorithms["rpi.alsc"]
    shading.pop("corner_strength", None)
    shading.update(
        n_iter=0,
        luminance_strength=1.0,
        luminance_lut=luminance,
        calibrations_Cr=[{"ct": 5000, "table": red}],
        calibrations_Cb=[{"ct": 5000, "table": blue}],
    )

    # The ISP represents raw black levels in a 16-bit scale. Replace any
    # gain-dependent defaults so they cannot override the measured offsets.
    black_level = algorithms.get("rpi.black_level")
    if black_level is None:
        black_level = {}
        updated["algorithms"].insert(0, {"rpi.black_level": black_level})
    black_level.pop("black_level_func", None)
    for channel, value in zip("rgb", black_levels):
        black_level.pop(f"black_level_func_{channel}", None)
        black_level[f"black_level_{channel}"] = round(value * IMX219_TO_ISP_SCALE)
    return updated


def imx219_raw_grids(frame, raw_format):
    """Measure four 12 by 16 Bayer grids from unpacked IMX219 raw data."""
    if raw_format not in BAYER_FORMATS:
        raise ValueError("Expected an unpacked 10-bit Bayer format")
    if frame.shape != (2464, 3280) or frame.dtype != np.dtype("<u2"):
        raise ValueError("Expected a 3280 × 2464 unpacked IMX219 raw frame")
    if frame.max() > 1023:
        raise ValueError("Raw samples exceed the 10-bit sensor range")

    grids = {"R": [], "G": [], "B": []}
    for index, colour in enumerate(raw_format[1:5]):
        channel = frame[index // 2::2, index % 2::2]
        if np.mean(channel >= 1020) > 0.001:
            raise ValueError("The blank field is overexposed")
        grid = np.array([
            [cell.mean() for cell in np.array_split(row, 16, axis=1)]
            for row in np.array_split(channel, 12, axis=0)
        ])
        grids[colour].append(grid)
    return np.array((grids["R"][0], *grids["G"], grids["B"][0]))


def calibrate_blank_field(reference, short_reference, exposure_ratio):
    """Fit black offsets at zero exposure and use them to correct the white field."""
    if not 0 < exposure_ratio <= 0.5:
        raise ValueError("The two exposures are too close for black-level calibration. "
                         "Use a longer exposure for the blank field.")

    # At fixed illumination and analogue gain, raw = offset + exposure * signal.
    offsets = (short_reference - exposure_ratio * reference) / (1 - exposure_ratio)
    offsets = np.stack((offsets[0], offsets[1:3].mean(axis=0), offsets[3]))
    black_levels = np.median(offsets, axis=(1, 2))
    low, high = np.percentile(offsets, (10, 90), axis=(1, 2))
    # An IMX219 targets code 64. Reject a fit far from this baseline or one
    # that varies across the field, as can happen with flickering illumination.
    if (not np.isfinite(black_levels).all()
            or np.any(abs(black_levels - IMX219_BLACK_LEVEL) > 32)
            or np.any(high - low > 8)):
        raise ValueError("Could not measure a stable black level. "
                         "Keep the blank field and illumination steady during calibration.")

    signals = reference - black_levels[[0, 1, 1, 2], None, None]
    if signals.min() < 32:
        raise ValueError("The blank field is too dark")
    tables, gains = lens_shading_tables(*signals)
    return tables, gains, black_levels
