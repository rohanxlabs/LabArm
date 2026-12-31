"""Build table, lighting, and explicit open composite rack geometry."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import mujoco

from tubesim.mechanical import rack_boxes, rack_hole_centers


@dataclass(frozen=True)
class RackLayout:
    positions: dict[str, list[float]]
    holes: dict[str, tuple[tuple[float, float, float], ...]]


def _close_vectors(a: list[float], b: list[float], tolerance: float = 1e-9) -> bool:
    return len(a) == len(b) and all(abs(x - y) <= tolerance for x, y in zip(a, b))


def add_geom(
    body: mujoco.MjsBody,
    *,
    name: str,
    geom_type: mujoco.mjtGeom,
    pos: list[float],
    size: list[float],
    rgba: list[float],
    contype: int = 1,
    conaffinity: int = 1,
    friction: list[float] | None = None,
    margin: float = 0.0,
    quat: list[float] | None = None,
) -> mujoco.MjsGeom:
    return body.add_geom(
        name=name,
        type=geom_type,
        pos=pos,
        size=size,
        quat=quat or [1.0, 0.0, 0.0, 0.0],
        rgba=rgba,
        contype=contype,
        conaffinity=conaffinity,
        condim=3,
        friction=friction or [0.5, 0.005, 0.0001],
        margin=margin,
    )


def add_environment(spec: mujoco.MjSpec, configs: dict[str, dict[str, Any]]) -> None:
    layout = configs["layout"]
    table = layout["table"]
    dims = table["dimensions"]
    length, width, height, thickness = (
        dims["length"], dims["width"], dims["height"], dims["thickness"]
    )
    table_center = layout["frames"]["table_top_T"]["translation"]
    color = table["material"]["color"]
    add_geom(
        spec.worldbody, name="lab_ground", geom_type=mujoco.mjtGeom.mjGEOM_PLANE,
        pos=[0.0, 0.0, -height], size=[2.0, 2.0, 0.1], rgba=[0.24, 0.27, 0.30, 1.0],
    )
    add_geom(
        spec.worldbody, name="lab_tabletop", geom_type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[table_center[0], table_center[1], table_center[2] - thickness / 2],
        size=[length / 2, width / 2, thickness / 2], rgba=color,
        friction=[table["friction"]["dynamic"], table["friction"]["rolling"], 0.0],
    )
    leg_width = table["support_width"]
    inset = table["support_inset"]
    leg_height = height - thickness
    for x_sign in (-1, 1):
        for y_sign in (-1, 1):
            add_geom(
                spec.worldbody,
                name=f"table_leg_{'left' if x_sign < 0 else 'right'}_"
                     f"{'front' if y_sign < 0 else 'rear'}",
                geom_type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[table_center[0] + x_sign * (length / 2 - inset),
                     table_center[1] + y_sign * (width / 2 - inset),
                     -height + leg_height / 2],
                size=[leg_width / 2, leg_width / 2, leg_height / 2],
                rgba=color,
            )
    lighting = layout["lighting"]
    ambient = lighting["ambient"]
    spec.visual.headlight.ambient = [
        value * ambient["intensity"] for value in ambient["color"]
    ]
    spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
    directional = lighting["directional"]
    spec.worldbody.add_light(
        name="lab_key_light", type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        pos=[0.3, -0.4, 1.5], dir=directional["direction"],
        diffuse=[value * directional["intensity"] for value in directional["color"]],
        specular=[0.25, 0.25, 0.25], castshadow=directional["cast_shadows"],
    )


def add_racks(spec: mujoco.MjSpec, configs: dict[str, dict[str, Any]]) -> RackLayout:
    """Add 2x4 input and four 1x4 output racks as unions of open collision boxes.

    `frames.rack_frames` is authoritative. The legacy world-position keys are
    checked against its one-time table-frame transform to catch drift.
    """
    layout = configs["layout"]
    rack_config = configs["rack"]
    geom_config = rack_config["geometry"]
    table_position = layout["frames"]["table_top_T"]["translation"]
    positions: dict[str, list[float]] = {}
    for name, frame in layout["frames"]["rack_frames"].items():
        if name not in layout["racks"]:
            continue
        world = [table_position[i] + frame["translation"][i] for i in range(3)]
        if not _close_vectors(world, layout["racks"][name]["position"]):
            raise ValueError(f"rack frame and world-position alias disagree: {name}")
        positions[name] = world

    definitions = [("input", rack_config["racks"]["input"])]
    definitions.extend((item["name"], item) for item in rack_config["racks"]["outputs"])
    tube_contact = configs["tube"]["contact_properties"]["rack"]
    friction = [tube_contact["friction_slide"], tube_contact["friction_torsion"],
                tube_contact["friction_roll"]]
    hole_map: dict[str, tuple[tuple[float, float, float], ...]] = {}
    for rack_key, definition in definitions:
        rack_name = definition["name"]
        pitch = float(definition.get("pitch", geom_config["pitch"]))
        body = spec.worldbody.add_body(name=rack_name, pos=positions[rack_key])
        boxes = rack_boxes(
            rows=definition["rows"], columns=definition["columns"],
            pitch=pitch, opening=geom_config["aperture_width"],
            edge_margin=geom_config["edge_margin"], depth=geom_config["guide_depth"],
            wall_height=geom_config["wall_height"],
            floor_thickness=geom_config["floor_thickness"],
            rack_height=geom_config["guide_depth"] + geom_config["floor_thickness"],
        )
        for index, box in enumerate(boxes):
            role_name = f"{rack_name}_{box.role}_{index:02d}"
            add_geom(
                body, name=role_name, geom_type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=list(box.center), size=[value / 2 for value in box.size],
                rgba=geom_config["material"].get("color", [0.82, 0.84, 0.86, 1.0]),
                friction=friction,
                margin=(geom_config["support_contact_margin"]
                        if box.role == "support_pad" else 0.0),
            )
        hole_map[rack_name] = rack_hole_centers(
            definition["rows"], definition["columns"], pitch
        )
    return RackLayout(positions, hole_map)
