"""Add independently dynamic tube bodies and restore deterministic initial state."""

from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Any

import mujoco

from tubesim.gripper.controller import (
    finger_position_for_opening,
    set_gripper_position,
)


@dataclass(frozen=True)
class TubePlacement:
    body_name: str
    category: str
    position: tuple[float, float, float]


def add_tubes(
    worldbody: mujoco.MjsBody,
    configs: dict[str, dict[str, Any]],
    input_holes: tuple[tuple[float, float, float], ...],
    input_rack_position: list[float],
) -> tuple[TubePlacement, ...]:
    """Add one free body with separate cylinder geoms per configured input hole."""
    tube = configs["tube"]
    dims = tube["dimensions"]
    physical = tube["physical_properties"]
    contact = tube["contact_properties"]["rack"]
    rack_config = configs["rack"]["geometry"]
    floor_top = rack_config["floor_thickness"]
    body_radius = dims["body_diameter"] / 2
    cap_radius = dims["cap_diameter"] / 2
    friction = [contact["friction_slide"], contact["friction_torsion"], contact["friction_roll"]]
    categories: list[str] = []
    for category, count in tube["category_distribution"].items():
        categories.extend([category] * count)
    if len(categories) != tube["tube_count"] or len(input_holes) != tube["tube_count"]:
        raise ValueError("tube count, category distribution, and input rack capacity must agree")

    holes = list(input_holes)
    seed = configs.get("seed")
    if seed is not None:
        # Random tube count, slots and colours; at most 4 per colour (output rack size).
        rng = random.Random(seed)
        count = rng.randint(4, len(holes))
        holes = rng.sample(holes, count)
        categories = rng.sample([c for c in tube["category_distribution"] for _ in range(4)], count)

    placements: list[TubePlacement] = []
    for index, (category, (local_x, local_y, _)) in enumerate(zip(categories, holes)):
        name = f"tube_{index:02d}"
        position = (
            input_rack_position[0] + local_x,
            input_rack_position[1] + local_y,
            input_rack_position[2] + floor_top,
        )
        body = worldbody.add_body(
            name=name,
            pos=[0.0, 0.0, 0.0],
            mass=physical["mass"],
            inertia=physical["inertia_com"],
            ipos=physical["com_offset"],
            iquat=[1.0, 0.0, 0.0, 0.0],
        )
        body.add_freejoint(name=f"{name}_free")
        body.add_geom(
            name=f"{name}_body_geom",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[0.0, 0.0, dims["body_length"] / 2],
            size=[body_radius, dims["body_length"] / 2, 0.0],
            mass=0.0,
            density=0.0,
            rgba=tube["materials"]["body_material"]["color"],
            contype=1,
            conaffinity=1,
            condim=3,
            friction=friction,
            margin=contact["contact_margin"],
        )
        body.add_geom(
            name=f"{name}_cap_geom",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[0.0, 0.0, dims["body_length"] + dims["cap_height"] / 2],
            size=[cap_radius, dims["cap_height"] / 2, 0.0],
            mass=0.0,
            density=0.0,
            rgba=tube["categories"][category]["cap_color"],
            contype=1,
            conaffinity=1,
            condim=3,
            friction=friction,
            margin=contact["contact_margin"],
        )
        placements.append(TubePlacement(name, category, position))
    return tuple(placements)


def initialize_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    configs: dict[str, dict[str, Any]],
    placements: tuple[TubePlacement, ...],
) -> None:
    """Reset to configured Panda home, open fingers, and deterministic tube poses."""
    mujoco.mj_resetData(model, data)
    home = configs["robot"]["workspace"]["home_position"]
    for index, position in enumerate(home, start=1):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{index}")
        if joint_id < 0:
            raise ValueError(f"missing Panda joint{index}")
        data.qpos[model.jnt_qposadr[joint_id]] = position
        data.ctrl[index - 1] = position

    gripper = configs["gripper"]["actuation"]
    finger_position = finger_position_for_opening(
        model, configs, float(gripper["max_opening"])
    )
    for name in ("finger_joint1", "finger_joint2"):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise ValueError(f"missing Panda finger joint {name}")
        data.qpos[model.jnt_qposadr[joint_id]] = finger_position
    set_gripper_position(
        model, data, configs, float(gripper["max_opening"])
    )

    for placement in placements:
        joint_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f"{placement.body_name}_free"
        )
        if joint_id < 0 or model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"tube free joint missing or wrong type: {placement.body_name}")
        address = model.jnt_qposadr[joint_id]
        data.qpos[address:address + 7] = [*placement.position, 1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)
