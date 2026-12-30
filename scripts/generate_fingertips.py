"""Generate preliminary ASCII STL fingertip visuals from configs/gripper.yaml."""

from __future__ import annotations

import math
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def cross(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def triangulate(poly: list[tuple[float, float]]) -> list[tuple[int, int, int]]:
    """Ear-clip a counter-clockwise simple polygon."""
    remaining = list(range(len(poly)))
    triangles: list[tuple[int, int, int]] = []
    while len(remaining) > 3:
        for j, current in enumerate(remaining):
            previous = remaining[j - 1]
            following = remaining[(j + 1) % len(remaining)]
            if cross(poly[previous], poly[current], poly[following]) <= 1e-14:
                continue
            if any(cross(poly[previous], poly[current], poly[k]) >= -1e-14
                   and cross(poly[current], poly[following], poly[k]) >= -1e-14
                   and cross(poly[following], poly[previous], poly[k]) >= -1e-14
                   for k in remaining if k not in (previous, current, following)):
                continue
            triangles.append((previous, current, following))
            remaining.pop(j)
            break
        else:
            raise ValueError("unable to triangulate fingertip profile")
    triangles.append(tuple(remaining))
    return triangles


def normal(a: tuple[float, float, float], b: tuple[float, float, float],
           c: tuple[float, float, float]) -> tuple[float, float, float]:
    u = (b[0]-a[0], b[1]-a[1], b[2]-a[2])
    v = (c[0]-a[0], c[1]-a[1], c[2]-a[2])
    n = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
    length = math.sqrt(sum(value * value for value in n))
    return tuple(value / length for value in n)  # type: ignore[return-value]


def write_stl(path: Path, width: float, depth: float, projection: float,
              length: float) -> None:
    mouth_half = depth
    # Cross-section has a concave 90-degree notch open toward +Z.
    profile = [(-width/2, -projection), (width/2, -projection),
               (width/2, depth), (mouth_half, depth), (0.0, 0.0),
               (-mouth_half, depth), (-width/2, depth)]
    caps = triangulate(profile)
    y0, y1 = -length/2, length/2
    front = [(x, y0, z) for x, z in profile]
    back = [(x, y1, z) for x, z in profile]
    faces: list[tuple[tuple[float, float, float], ...]] = []
    for i, j, k in caps:
        faces.append((front[i], front[k], front[j]))
        faces.append((back[i], back[j], back[k]))
    for i in range(len(profile)):
        nxt = (i + 1) % len(profile)
        faces.extend(((front[i], back[i], back[nxt]),
                      (front[i], back[nxt], front[nxt])))
    lines = ["solid v_groove_fingertip"]
    for a, b, c in faces:
        n = normal(a, b, c)
        lines.append(f"  facet normal {n[0]:.9g} {n[1]:.9g} {n[2]:.9g}")
        lines.append("    outer loop")
        for x, y, z in (a, b, c):
            lines.append(f"      vertex {x:.9g} {y:.9g} {z:.9g}")
        lines.extend(("    endloop", "  endfacet"))
    lines.append("endsolid v_groove_fingertip")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def main() -> None:
    cfg = yaml.safe_load((ROOT / "configs/gripper.yaml").read_text(encoding="utf-8"))
    groove = cfg["v_groove_geometry"]
    width = groove["fingertip_thickness"]
    depth = groove["groove_depth"]
    projection = groove["fingertip_projection_from_vertex"]
    length = groove["fingertip_length"]
    for name in ("v_groove_left.stl", "v_groove_right.stl"):
        write_stl(ROOT / "assets/meshes/fingertips" / name, width, depth, projection, length)


if __name__ == "__main__":
    main()
