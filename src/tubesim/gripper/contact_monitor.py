"""Read-only contact observations for the custom gripper and dynamic tubes."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class GripperContact:
    """One active contact between a Panda finger and a selected tube geom."""

    finger_name: str
    finger_geom: str
    tube_geom: str
    position: tuple[float, float, float]
    distance: float
    normal_force: float


def _is_descendant(
    model: mujoco.MjModel,
    body_id: int,
    ancestor_id: int,
) -> bool:
    current = body_id
    while current > 0:
        if current == ancestor_id:
            return True
        current = int(model.body_parentid[current])
    return body_id == ancestor_id


def _geom_name(model: mujoco.MjModel, geom_id: int) -> str:
    return (
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
        or f"geom_{geom_id}"
    )


def tube_geom_ids(
    model: mujoco.MjModel,
    tube_body_id: int,
) -> tuple[int, ...]:
    """Return collision geoms attached to a tube body and its descendants."""
    if tube_body_id <= 0 or tube_body_id >= model.nbody:
        raise ValueError(f"invalid tube body id {tube_body_id}")
    return tuple(
        geom_id
        for geom_id in range(model.ngeom)
        if _is_descendant(
            model, int(model.geom_bodyid[geom_id]), tube_body_id
        )
    )


def get_gripper_contacts(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_geom_ids: tuple[int, ...] | list[int],
) -> tuple[GripperContact, ...]:
    """Return active finger-to-tube contacts and their MuJoCo normal forces."""
    tube_geoms = set(int(geom_id) for geom_id in tube_geom_ids)
    if not tube_geoms or any(
        geom_id < 0 or geom_id >= model.ngeom for geom_id in tube_geoms
    ):
        raise ValueError("tube_geom_ids must contain valid compiled geom ids")

    fingers: dict[str, int] = {}
    for finger_name in ("left_finger", "right_finger"):
        body_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, finger_name
        )
        if body_id < 0:
            raise ValueError(f"compiled Panda model is missing {finger_name}")
        fingers[finger_name] = body_id

    observations: list[GripperContact] = []
    for contact_id in range(data.ncon):
        contact = data.contact[contact_id]
        if contact.dist > 0.0:
            continue
        geom1, geom2 = int(contact.geom1), int(contact.geom2)
        first_tube, second_tube = geom1 in tube_geoms, geom2 in tube_geoms
        if first_tube == second_tube:
            continue
        finger_geom = geom2 if first_tube else geom1
        tube_geom = geom1 if first_tube else geom2
        finger_body = int(model.geom_bodyid[finger_geom])
        finger_name = next(
            (
                name
                for name, body_id in fingers.items()
                if _is_descendant(model, finger_body, body_id)
            ),
            None,
        )
        if finger_name is None:
            continue

        wrench = np.zeros(6)
        mujoco.mj_contactForce(model, data, contact_id, wrench)
        force = float(np.linalg.norm(wrench[:3]))
        observations.append(
            GripperContact(
                finger_name=finger_name,
                finger_geom=_geom_name(model, finger_geom),
                tube_geom=_geom_name(model, tube_geom),
                position=tuple(float(value) for value in contact.pos),
                distance=float(contact.dist),
                normal_force=force,
            )
        )
    return tuple(observations)
