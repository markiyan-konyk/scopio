from copy import deepcopy

import numpy as np


BAYER_FORMATS = ("SBGGR10", "SGBRG10", "SGRBG10", "SRGGB10")
IMX219_BLACK_LEVEL = 64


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


def tuning_with_lens_shading(tuning, luminance, red, blue):
    """Return vc4 tuning for an IMX219 used with microscope optics."""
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
    if "rpi.geq" not in algorithms:
        raise ValueError("Base camera tuning has no rpi.geq block")
    shading = algorithms["rpi.alsc"]
    shading.pop("corner_strength", None)
    shading.update(
        n_iter=0,
        luminance_strength=1.0,
        luminance_lut=luminance,
        calibrations_Cr=[{"ct": 5000, "table": red}],
        calibrations_Cb=[{"ct": 5000, "table": blue}],
    )

    # Like OpenFlexure's PiCamera2 calibration, keep green equalisation active
    # across the full range so the ISP averages both Bayer green planes.
    algorithms["rpi.geq"]["offset"] = 65535
    return updated


def tables_from_imx219_raw(frame, raw_format):
    """Calculate shading and white balance from unpacked IMX219 raw data."""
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
            [cell.mean() - IMX219_BLACK_LEVEL for cell in np.array_split(row, 16, axis=1)]
            for row in np.array_split(channel, 12, axis=0)
        ])
        if grid.min() < 32:
            raise ValueError("The blank field is too dark")
        grids[colour].append(grid)
    return lens_shading_tables(grids["R"][0], *grids["G"], grids["B"][0])
