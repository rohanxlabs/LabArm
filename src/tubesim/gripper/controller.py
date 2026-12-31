"""Commands for the original Panda tendon-driven gripper actuator."""

from __future__ import annotations

from typing import Any

import mujoco
import numpy as np


_FINGER_JOINT_NAMES = ("finger_joint1", "finger_joint2")
_GRIPPER_ACTUATOR_NAME = "actuator8"


def _finger_joint_ids(model: mujoco.MjModel) -> tuple[int, int]:
    joint_ids = tuple(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        for name in _FINGER_JOINT_NAMES
    )
    if any(joint_id < 0 for joint_id in joint_ids):
        raise ValueError("compiled Panda model is missing a gripper finger joint")
    return joint_ids


def finger_position_for_opening(
    model: mujoco.MjModel,
    configs: dict[str, dict[str, Any]],
    target_width: float,
) -> float:
    """Convert vertex-plane opening to the synchronized per-finger joint position."""
    if not np.isfinite(target_width):
        raise ValueError("target gripper opening must be finite")

    actuation = configs["gripper"]["actuation"]
    configured_min = float(actuation["min_opening"])
    configured_max = float(actuation["max_opening"])
    design_opening = float(actuation["design_grasp_opening"])
    if target_width < configured_min or target_width > configured_max:
        raise ValueError(
            f"target gripper opening {target_width:.9g} m is outside configured "
            f"limits [{configured_min:.9g}, {configured_max:.9g}] m"
        )

    joint_ids = _finger_joint_ids(model)
    ranges = np.asarray([model.jnt_range[joint_id] for joint_id in joint_ids])
    if not np.isfinite(ranges).all() or not np.allclose(ranges[0], ranges[1]):
        raise ValueError("gripper finger joints must have matching finite ranges")

    lower, upper = (float(value) for value in ranges[0])
    minimum_width = design_opening + 2.0 * lower
    maximum_width = design_opening + 2.0 * upper
    if target_width < minimum_width - 1e-12 or target_width > maximum_width + 1e-12:
        raise ValueError(
            f"target gripper opening {target_width:.9g} m cannot be represented "
            f"within compiled finger limits [{minimum_width:.9g}, "
            f"{maximum_width:.9g}] m"
        )
    return lower + (target_width - design_opening) / 2.0


def set_gripper_position(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    configs: dict[str, dict[str, Any]],
    target_width: float,
) -> None:
    """Set the original tendon actuator target for a vertex-plane opening in metres."""
    finger_position = finger_position_for_opening(model, configs, target_width)
    joint_id = _finger_joint_ids(model)[0]
    joint_low, joint_high = (float(value) for value in model.jnt_range[joint_id])
    actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, _GRIPPER_ACTUATOR_NAME
    )
    if actuator_id < 0:
        raise ValueError(f"compiled Panda model is missing {_GRIPPER_ACTUATOR_NAME}")
    if not model.actuator_ctrllimited[actuator_id]:
        raise ValueError("original Panda gripper actuator must retain its control limits")
    if int(model.actuator_trntype[actuator_id]) != int(mujoco.mjtTrn.mjTRN_TENDON):
        raise ValueError("original Panda gripper actuator must remain tendon-driven")

    ctrl_low, ctrl_high = (
        float(value) for value in model.actuator_ctrlrange[actuator_id]
    )
    if joint_high <= joint_low or ctrl_high <= ctrl_low:
        raise ValueError("compiled gripper joint and actuator ranges must be positive")
    control = ctrl_low + (
        (finger_position - joint_low)
        / (joint_high - joint_low)
        * (ctrl_high - ctrl_low)
    )
    if not np.isfinite(control) or control < ctrl_low - 1e-9 or control > ctrl_high + 1e-9:
        raise ValueError("calculated gripper target exceeds the compiled actuator range")
    data.ctrl[actuator_id] = control
