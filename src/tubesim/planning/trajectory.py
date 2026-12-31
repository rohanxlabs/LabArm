"""Smooth minimum-jerk pose and joint target interpolation."""

from __future__ import annotations

import mink
import numpy as np


def minimum_jerk_fraction(fraction: float) -> float:
    """Return a clamped quintic time-scaling fraction with zero endpoint speed."""
    value = float(np.clip(fraction, 0.0, 1.0))
    return value**3 * (10.0 + value * (-15.0 + 6.0 * value))


def interpolate_pose(start: mink.SE3, target: mink.SE3, fraction: float) -> mink.SE3:
    """Interpolate translation linearly in W and orientation with SO(3) SLERP."""
    scale = minimum_jerk_fraction(fraction)
    position = start.translation() + scale * (target.translation() - start.translation())
    rotation = start.rotation().interpolate(target.rotation(), scale)
    return mink.SE3.from_rotation_and_translation(rotation, position)


def interpolate_joints(start: np.ndarray, target: np.ndarray, fraction: float) -> np.ndarray:
    """Interpolate joint vectors with the same minimum-jerk time scaling."""
    start = np.asarray(start, dtype=float)
    target = np.asarray(target, dtype=float)
    if start.shape != target.shape or start.ndim != 1:
        raise ValueError("joint interpolation endpoints must be same-shaped vectors")
    return start + minimum_jerk_fraction(fraction) * (target - start)
