"""Basic bilateral-contact stability check for a tube held by the Panda gripper."""

from __future__ import annotations

import mujoco

from tubesim.gripper.contact_monitor import get_gripper_contacts, tube_geom_ids


def is_grasp_stable(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_body_id: int,
    min_contacts: int = 2,
    min_force: float = 0.10,
) -> bool:
    """Require contact count and configured force on both synchronized fingers."""
    if min_contacts < 2:
        raise ValueError("a stable grasp requires at least one contact per finger")
    if min_force < 0.0:
        raise ValueError("minimum grasp force cannot be negative")

    contacts = get_gripper_contacts(
        model, data, tube_geom_ids(model, tube_body_id)
    )
    if len(contacts) < min_contacts:
        return False
    finger_force = {
        "left_finger": 0.0,
        "right_finger": 0.0,
    }
    for contact in contacts:
        finger_force[contact.finger_name] += contact.normal_force
    return all(force >= min_force for force in finger_force.values())
