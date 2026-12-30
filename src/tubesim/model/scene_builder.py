"""Compose the installed Menagerie Panda with the LabArm environment."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import mujoco_menagerie

from tubesim.model.environment import RackLayout, add_environment, add_geom, add_racks
from tubesim.model.tube import TubePlacement, add_tubes


@dataclass(frozen=True)
class SceneBundle:
    model: mujoco.MjModel
    tube_placements: tuple[TubePlacement, ...]
    rack_layout: RackLayout
    panda_xml: Path


def _add_v_groove_to_panda(
    spec: mujoco.MjSpec,
    configs: dict[str, dict[str, Any]],
    config_dir: Path,
) -> None:
    """Add V contacts and visual pads to the original synchronized Panda fingers."""
    groove = configs["gripper"]["v_groove_geometry"]
    depth = groove["groove_depth"]
    half_angle = math.radians(groove["groove_angle"]) / 2
    face_angle = math.pi / 2 - half_angle
    half_length = depth / math.cos(half_angle) / 2
    half_thickness = groove["contact_face_thickness"] / 2
    half_height = groove["fingertip_length"] / 2
    color = configs["gripper"]["material"]["color"]
    contact = configs["gripper"]["contact_properties"]
    friction = [contact["friction_slide"], contact["friction_torsion"],
                contact["friction_roll"]]

    left_finger = spec.body("left_finger")
    stock_pads = [
        geom for geom in left_finger.geoms
        if geom.type == mujoco.mjtGeom.mjGEOM_BOX and geom.contype != 0
    ]
    if len(stock_pads) != 5:
        raise ValueError(f"expected five stock fingertip pads, found {len(stock_pads)}")
    stock_pad = max(stock_pads, key=lambda geom: math.prod(geom.size))
    pad_center_z = float(stock_pad.pos[2])
    tcp_z = float(left_finger.pos[2]) + pad_center_z
    configured_tcp = configs["layout"]["frames"]["tcp_P"]["translation"]
    if abs(float(configured_tcp[2]) - tcp_z) > 1e-6:
        raise ValueError(
            f"configured TCP z={configured_tcp[2]} does not match Panda pad centre z={tcp_z}"
        )

    mesh_names = {}
    for side in ("left", "right"):
        mesh_path = (config_dir.parent / groove[f"mesh_{side}"]).resolve()
        mesh_text = mesh_path.read_text(encoding="ascii")
        vertices = [
            tuple(float(value) for value in match.groups())
            for match in re.finditer(r"\bvertex ([^ ]+) ([^ ]+) ([^\n]+)", mesh_text)
        ]
        if not vertices or len(vertices) % 3:
            raise ValueError(f"invalid ASCII fingertip STL: {mesh_path}")
        mesh_name = f"labarm_v_groove_{side}_visual"
        spec.add_mesh(
            name=mesh_name,
            uservert=[value for vertex in vertices for value in vertex],
            userface=list(range(len(vertices))),
            inertia=0,
        )
        mesh_names[side] = mesh_name
    hand = spec.body("hand")
    site_name = configs["robot"]["robot"]["end_effector_site"]
    hand.add_site(name=site_name, pos=configured_tcp, quat=[1.0, 0.0, 0.0, 0.0])

    for finger_name, side in (("left_finger", "left"), ("right_finger", "right")):
        finger = spec.body(finger_name)
        stock_finger_pads = [
            geom for geom in finger.geoms
            if geom.type == mujoco.mjtGeom.mjGEOM_BOX and geom.contype != 0
        ]
        if len(stock_finger_pads) != 5:
            raise ValueError(
                f"expected five stock fingertip pads on {finger_name}, "
                f"found {len(stock_finger_pads)}"
            )
        for geom in stock_finger_pads:
            geom.contype = 0
            geom.conaffinity = 0
        finger.add_geom(
            name=f"{finger_name}_v_visual", type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=mesh_names[side],
            pos=[0.0, depth, pad_center_z],
            quat=[math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0],
            rgba=color, contype=0, conaffinity=0,
        )
        mouth_half_width = depth * math.tan(half_angle)
        for side, angle in (("negative_x", face_angle), ("positive_x", -face_angle)):
            x = -mouth_half_width / 2 if side == "negative_x" else mouth_half_width / 2
            add_geom(
                finger, name=f"{finger_name}_v_contact_{side}",
                geom_type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[x, depth / 2, pad_center_z],
                size=[half_length, half_thickness, half_height],
                rgba=color,
                friction=friction,
                quat=[math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2)],
            )


def build_scene(
    configs: dict[str, dict[str, Any]],
    config_dir: Path,
) -> SceneBundle:
    """Build the integrated model from the installed Menagerie Panda XML."""
    robot_name = configs["robot"]["robot"]["model_name"]
    panda_xml = mujoco_menagerie.get(robot_name).xml("panda")
    spec = mujoco.MjSpec.from_file(str(panda_xml))
    _add_v_groove_to_panda(spec, configs, config_dir)
    add_environment(spec, configs)
    rack_layout = add_racks(spec, configs)
    input = configs["rack"]["racks"]["input"]
    placements = add_tubes(
        spec.worldbody,
        configs,
        rack_layout.holes[input["name"]],
        rack_layout.positions["input"],
    )

    simulation = configs["simulation"]["simulation"]
    spec.option.timestep = simulation["timestep"]
    spec.option.gravity = simulation["gravity"]
    spec.option.iterations = simulation["solver_iterations"]
    spec.option.tolerance = simulation["tolerance"]
    integrators = {
        "euler": mujoco.mjtIntegrator.mjINT_EULER,
        "rk4": mujoco.mjtIntegrator.mjINT_RK4,
        "implicit": mujoco.mjtIntegrator.mjINT_IMPLICIT,
        "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
    }
    spec.option.integrator = integrators[simulation["integrator"].lower()]
    return SceneBundle(spec.compile(), placements, rack_layout, Path(panda_xml))
