"""Safe joint-position target delivery to the original Panda arm servos."""

from __future__ import annotations

import numpy as np
import mujoco

from tubesim.robot.robot_state import arm_actuator_ids, arm_joint_ids


def clamp_arm_targets(
    model: mujoco.MjModel,
    targets: np.ndarray,
    joint_limit_buffer: float = 0.0,
) -> np.ndarray:
    """Validate and clamp seven arm targets to compiled limits and a safety margin."""
    target = np.asarray(targets, dtype=float)
    if target.shape != (7,) or not np.isfinite(target).all():
        raise ValueError("arm position targets must be a finite seven-element vector")
    if joint_limit_buffer < 0:
        raise ValueError("joint limit buffer cannot be negative")
    bounds = np.array([model.jnt_range[joint_id] for joint_id in arm_joint_ids(model)])
    lower = bounds[:, 0] + joint_limit_buffer
    upper = bounds[:, 1] - joint_limit_buffer
    if np.any(lower > upper):
        raise ValueError("joint limit buffer leaves an empty Panda joint range")
    return np.clip(target, lower, upper)


def set_arm_position_targets(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    targets: np.ndarray,
    joint_limit_buffer: float = 0.0,
) -> np.ndarray:
    """Write seven position targets without changing any non-arm actuator control."""
    bounded = clamp_arm_targets(model, targets, joint_limit_buffer)
    for actuator_id, target in zip(arm_actuator_ids(model), bounded, strict=True):
        if not model.actuator_ctrllimited[actuator_id]:
            raise ValueError(f"Panda position actuator {actuator_id} has no control limit")
        low, high = model.actuator_ctrlrange[actuator_id]
        if target < low - 1e-9 or target > high + 1e-9:
            raise ValueError(f"arm target {target} exceeds actuator {actuator_id} control range")
        data.ctrl[actuator_id] = target
    return bounded
