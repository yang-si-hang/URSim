"""Rigid transform helpers shared by URSim runtime and verification code."""

from collections.abc import Sequence

import numpy as np


def quaternion_xyzw_to_matrix(quaternion: Sequence[float] | np.ndarray) -> np.ndarray:
    """Convert a finite XYZW quaternion to a proper float64 rotation matrix."""
    values = np.asarray(quaternion, dtype=np.float64)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError("quaternion must contain four finite XYZW values")
    scale = float(np.max(np.abs(values)))
    if scale == 0.0:
        raise ValueError("quaternion must be nonzero")
    scaled = values / scale
    x, y, z, w = scaled / np.linalg.norm(scaled)
    return np.asarray(
        (
            (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
            (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
            (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
        ),
        dtype=np.float64,
    )
