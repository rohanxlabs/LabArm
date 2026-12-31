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


def _configure_compiled_gripper(
    model: mujoco.MjModel,
    configs: dict[str, dict[str, Any]],
) -> None:
    """Apply the validated tendon stiffness and native finger collision policy."""
    actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "actuator8"
    )
    if actuator_id < 0:
        raise ValueError("compiled Panda model is missing gripper actuator8")
    if int(model.actuator_trntype[actuator_id]) != int(mujoco.mjtTrn.mjTRN_TENDON):
        raise ValueError("Panda actuator8 must remain tendon-driven")
    if list(model.actuator_ctrlrange[actuator_id]) != [0.0, 255.0]:
        raise ValueError("Panda actuator8 control range must remain [0, 255]")
    if list(model.actuator_forcerange[actuator_id]) != [-100.0, 100.0]:
        raise ValueError("Panda actuator8 force range must remain [-100, 100] N")
    if abs(float(model.actuator_biasprm[actuator_id, 2]) + 10.0) > 1e-9:
        raise ValueError("Panda actuator8 damping must remain 10 N*s/m")

    stiffness = float(configs["gripper"]["actuation"]["position_stiffness"])
    if not math.isfinite(stiffness) or stiffness <= 0.0:
        raise ValueError("gripper position_stiffness must be finite and positive")
    model.actuator_biasprm[actuator_id, 1] = -stiffness

    selected: dict[str, list[int]] = {"left_finger": [], "right_finger": []}
    for geom_id in range(model.ngeom):
        if int(model.geom_type[geom_id]) != int(mujoco.mjtGeom.mjGEOM_MESH):
            continue
        body_id = int(model.geom_bodyid[geom_id])
        body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        mesh_id = int(model.geom_dataid[geom_id])
        mesh_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mesh_id)
        if (
            body_name in selected
            and mesh_name == "finger_0"
            and (
                model.geom_contype[geom_id] != 0
                or model.geom_conaffinity[geom_id] != 0
            )
        ):
            selected[body_name].append(geom_id)

    if any(len(geom_ids) != 1 for geom_ids in selected.values()):
        raise ValueError(
            "expected exactly one native finger_0 mesh on each Panda finger; "
            f"found { {name: len(ids) for name, ids in selected.items()} }"
        )
    for geom_ids in selected.values():
        geom_id = geom_ids[0]
        model.geom_contype[geom_id] = 0
        model.geom_conaffinity[geom_id] = 0

    v_faces = [
        geom_id
        for geom_id in range(model.ngeom)
        if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or "")
        .startswith(("left_finger_v_contact_", "right_finger_v_contact_"))
    ]
    if len(v_faces) != 4 or any(
        model.geom_contype[geom_id] == 0
        or model.geom_conaffinity[geom_id] == 0
        for geom_id in v_faces
    ):
        raise ValueError("all four custom V-face collision geoms must remain active")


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
    configured_tcp_quaternion = configs["layout"]["frames"]["tcp_P"]["quaternion_wxyz"]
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
    hand.add_site(name=site_name, pos=configured_tcp, quat=configured_tcp_quaternion)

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
    model = spec.compile()
    _configure_compiled_gripper(model, configs)
    return SceneBundle(model, placements, rack_layout, Path(panda_xml))
