from copy import deepcopy

import numpy as np


def lens_shading_tables(red, green_red, green_blue, blue):
    """Return luminance, red and blue shading tables from RGGB signal grids."""
    channels = np.asarray((red, green_red, green_blue, blue), dtype=float)
    if channels.shape != (4, 12, 16):
        raise ValueError("Expected four 12 × 16 Bayer signal grids")
    if not np.isfinite(channels).all() or np.any(channels <= 0):
        raise ValueError("The blank field has invalid or insufficient signal")
    red, green_red, green_blue, blue = channels
    green = (green_red + green_blue) / 2
    luminance = green.max() / green
    red_shading = green / red
    blue_shading = green / blue
    return (
        luminance.ravel().tolist(),
        (red_shading / np.median(red_shading)).ravel().tolist(),
        (blue_shading / np.median(blue_shading)).ravel().tolist(),
    )


def tuning_with_lens_shading(tuning, luminance, red, blue):
    """Return vc4 tuning with the measured lens-shading tables."""
    tables = []
    for table in (luminance, red, blue):
        values = np.asarray(table, dtype=float)
        if values.shape != (192,) or not np.isfinite(values).all() or np.any(values <= 0):
            raise ValueError("Expected 192 finite, positive gains per shading table")
        tables.append(values.tolist())
    luminance, red, blue = tables

    updated = deepcopy(tuning)
    for algorithm in updated.get("algorithms", []):
        if "rpi.alsc" in algorithm:
            algorithm["rpi.alsc"].update(
                n_iter=0,
                luminance_strength=1.0,
                luminance_lut=luminance,
                calibrations_Cr=[{"ct": 5000, "table": red}],
                calibrations_Cb=[{"ct": 5000, "table": blue}],
            )
            return updated
    raise ValueError("Base camera tuning has no rpi.alsc block")


def tables_from_imx219_raw(frame):
    """Calculate lens shading from a full-resolution, unpacked BGGR10 frame."""
    if frame.shape != (2464, 3280) or frame.dtype != np.dtype("<u2"):
        raise ValueError("Expected a 3280 × 2464 unpacked IMX219 raw frame")
    if frame.max() > 1023:
        raise ValueError("Raw samples exceed the 10-bit sensor range")

    grids = []
    for channel in (
        frame[1::2, 1::2],
        frame[1::2, 0::2],
        frame[0::2, 1::2],
        frame[0::2, 0::2],
    ):
        if np.mean(channel >= 1020) > 0.001:
            raise ValueError("The blank field is overexposed")
        grid = np.array([
            [cell.mean() - 64 for cell in np.array_split(row, 16, axis=1)]
            for row in np.array_split(channel, 12, axis=0)
        ])
        if grid.min() < 32:
            raise ValueError("The blank field is too dark")
        grids.append(grid)
    return lens_shading_tables(*grids)
