"""Pure geometric calculations for the Phase 1 mechanical design.

All lengths are metres, masses kilograms, and angles radians. These helpers do
not construct or mutate a MuJoCo model.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin, tan

Vector3 = tuple[float, float, float]
Matrix3 = tuple[tuple[float, float, float], ...]


@dataclass(frozen=True)
class TubeMassProperties:
    body_mass: float
    cap_mass: float
    com_z: float
    inertia_com: Matrix3
    effective_density: float


@dataclass(frozen=True)
class Box:
    """Axis-aligned rack collision box in rack-local coordinates."""

    center: Vector3
    size: Vector3
    role: str


def tube_mass_properties(
    body_diameter: float,
    body_length: float,
    cap_diameter: float,
    cap_height: float,
    total_mass: float,
) -> TubeMassProperties:
    """Allocate mass uniformly over two solid-cylinder collision volumes."""
    if min(body_diameter, body_length, cap_diameter, cap_height, total_mass) <= 0:
        raise ValueError("tube dimensions and mass must be positive")
    rb, rc = body_diameter / 2, cap_diameter / 2
    vb = 3.141592653589793 * rb**2 * body_length
    vc = 3.141592653589793 * rc**2 * cap_height
    density = total_mass / (vb + vc)
    mb, mc = density * vb, density * vc
    z_body, z_cap = body_length / 2, body_length + cap_height / 2
    com = (mb * z_body + mc * z_cap) / total_mass
    # Inertia tensors about each cylinder's centre, then shift to combined COM.
    ib_z = 0.5 * mb * rb**2
    ib_xy = mb * (3 * rb**2 + body_length**2) / 12
    ic_z = 0.5 * mc * rc**2
    ic_xy = mc * (3 * rc**2 + cap_height**2) / 12
    ixx = ib_xy + mb * (z_body - com) ** 2 + ic_xy + mc * (z_cap - com) ** 2
    izz = ib_z + ic_z
    return TubeMassProperties(
        mb, mc, com,
        ((ixx, 0.0, 0.0), (0.0, ixx, 0.0), (0.0, 0.0, izz)), density,
    )


def v_groove_geometry(tube_diameter: float, included_angle_rad: float) -> dict[str, float]:
    """Return tangent V geometry for a centred circular tube in a symmetric V."""
    if tube_diameter <= 0 or not 0 < included_angle_rad < 3.141592653589793:
        raise ValueError("positive diameter and included angle in (0, pi) required")
    radius = tube_diameter / 2
    half = included_angle_rad / 2
    depth = radius / sin(half)
    mouth = 2 * depth * tan(half)
    return {"radius": radius, "depth": depth, "mouth_width": mouth,
            "contact_x": radius * cos(half), "contact_y": radius * sin(half)}


def insertion_budget(lateral_error: float, insertion_depth: float,
                     insertion_angle_rad: float, radial_clearance: float) -> dict[str, float | bool]:
    """Evaluate lateral + depth*tan(angle) <= radial clearance."""
    if min(lateral_error, insertion_depth, radial_clearance) < 0:
        raise ValueError("error, depth, and clearance must be nonnegative")
    angular = insertion_depth * tan(abs(insertion_angle_rad))
    total = lateral_error + angular
    return {"angular_error": angular, "total_error": total,
            "margin": radial_clearance - total, "passes": total <= radial_clearance}


def rack_boxes(rows: int, columns: int, pitch: float, opening: float,
               edge_margin: float, depth: float, wall_height: float,
               floor_thickness: float, rack_height: float | None = None) -> tuple[Box, ...]:
    """Build explicit bars around square openings plus a separate floor per hole.

    The top is open. No box spans an opening in the insertion depth interval.
    """
    if rows < 1 or columns < 1 or min(pitch, opening, depth, wall_height,
                                     floor_thickness) <= 0 or edge_margin < 0:
        raise ValueError("invalid rack dimensions")
    if opening >= pitch:
        raise ValueError("opening must be smaller than pitch")
    length = (columns - 1) * pitch + opening + 2 * edge_margin
    width = (rows - 1) * pitch + opening + 2 * edge_margin
    rack_height = rack_height if rack_height is not None else depth + floor_thickness
    if rack_height < depth:
        raise ValueError("rack height must cover the guide depth")
    z_wall = rack_height - depth / 2
    boxes: list[Box] = []
    # Perimeter rails, leaving the whole top and all aperture columns open.
    rail = edge_margin
    if rail:
        for x in (-length / 2 + rail / 2, length / 2 - rail / 2):
            boxes.append(Box((x, 0, z_wall), (rail, width, wall_height), "perimeter_rail"))
        inner_len = length - 2 * rail
        for y in (-width / 2 + rail / 2, width / 2 - rail / 2):
            boxes.append(Box((0, y, z_wall), (inner_len, rail, wall_height), "perimeter_rail"))
    # Internal cross bars between apertures; these are the 6 mm webs at 22/16.
    web = pitch - opening
    for col in range(columns - 1):
        x = -((columns - 1) * pitch) / 2 + (col + 0.5) * pitch
        boxes.append(Box((x, 0, z_wall), (web, width - 2 * rail, wall_height), "column_web"))
    for row in range(rows - 1):
        y = -((rows - 1) * pitch) / 2 + (row + 0.5) * pitch
        boxes.append(Box((0, y, z_wall), (length - 2 * rail, web, wall_height), "row_web"))
    # Individual support pads sit at z=-depth and do not close the sides.
    for row in range(rows):
        y = (row - (rows - 1) / 2) * pitch
        for col in range(columns):
            x = (col - (columns - 1) / 2) * pitch
            boxes.append(Box((x, y, floor_thickness / 2),
                             (opening, opening, floor_thickness), "support_pad"))
    return tuple(boxes)


def transform_point(translation: Vector3, quaternion_wxyz: tuple[float, float, float, float],
                    point: Vector3) -> Vector3:
    """Apply a rigid transform using a unit quaternion in [w,x,y,z] order."""
    w, x, y, z = quaternion_wxyz
    norm = (w*w + x*x + y*y + z*z) ** 0.5
    if abs(norm - 1.0) > 1e-9:
        raise ValueError("quaternion must be unit length")
    # q * [0,p] * conjugate(q), expanded.
    px, py, pz = point
    qx = (1 - 2*(y*y + z*z))*px + 2*(x*y - z*w)*py + 2*(x*z + y*w)*pz
    qy = 2*(x*y + z*w)*px + (1 - 2*(x*x + z*z))*py + 2*(y*z - x*w)*pz
    qz = 2*(x*z - y*w)*px + 2*(y*z + x*w)*py + (1 - 2*(x*x + y*y))*pz
    return (translation[0] + qx, translation[1] + qy, translation[2] + qz)


def rack_hole_centers(rows: int, columns: int, pitch: float) -> tuple[Vector3, ...]:
    """Return row-major hole centres in rack-local XY, z=0 at rack bottom datum."""
    return tuple(((col - (columns - 1) / 2) * pitch,
                  (row - (rows - 1) / 2) * pitch, 0.0)
                 for row in range(rows) for col in range(columns))
