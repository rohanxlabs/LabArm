"""Read the arm joints and configured TCP from a compiled MuJoCo model."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class ArmState:
    """Current arm joint state and TCP pose in world coordinates."""

    position: np.ndarray
    velocity: np.ndarray
    tcp_position: np.ndarray
    tcp_rotation: np.ndarray


def arm_joint_ids(model: mujoco.MjModel) -> tuple[int, ...]:
    """Return compiled joint IDs in Panda arm order, validating all seven names."""
    ids = tuple(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{index}")
        for index in range(1, 8)
    )
    if any(joint_id < 0 for joint_id in ids):
        raise ValueError("compiled Panda model is missing one or more arm joints")
    if any(model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE for joint_id in ids):
        raise ValueError("all seven Panda arm joints must be hinge joints")
    return ids


def arm_actuator_ids(model: mujoco.MjModel) -> tuple[int, ...]:
    """Map the seven arm joints to their original joint-position actuators."""
    result: list[int] = []
    for joint_id in arm_joint_ids(model):
        matches = [
            actuator_id
            for actuator_id in range(model.nu)
            if model.actuator_trntype[actuator_id] == mujoco.mjtTrn.mjTRN_JOINT
            and model.actuator_trnid[actuator_id, 0] == joint_id
        ]
        if len(matches) != 1:
            joint_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            raise ValueError(f"expected one original position actuator for {joint_name}")
        actuator_id = matches[0]
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
        if name != f"actuator{len(result) + 1}":
            raise ValueError(f"unexpected Panda actuator mapping for arm joint: {name}")
        result.append(actuator_id)
    if len(set(result)) != 7:
        raise ValueError("Panda arm actuators must map one-to-one to arm joints")
    return tuple(result)


def read_arm_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_name: str = "labarm_tcp",
) -> ArmState:
    """Read the seven arm hinge states and TCP world pose from current MuJoCo data."""
    positions = np.array(
        [data.qpos[model.jnt_qposadr[joint_id]] for joint_id in arm_joint_ids(model)],
        dtype=float,
    )
    velocities = np.array(
        [data.qvel[model.jnt_dofadr[joint_id]] for joint_id in arm_joint_ids(model)],
        dtype=float,
    )
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    if site_id < 0:
        raise ValueError(f"compiled model is missing TCP site {site_name!r}")
    mujoco.mj_forward(model, data)
    return ArmState(
        position=positions,
        velocity=velocities,
        tcp_position=data.site_xpos[site_id].copy(),
        tcp_rotation=data.site_xmat[site_id].reshape(3, 3).copy(),
    )
