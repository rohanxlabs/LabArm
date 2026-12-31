"""Run the sort over many random seeds and report success, error, collisions and time."""

from __future__ import annotations

import copy
import csv
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco

from tubesim.config import load_configs
from tubesim.model.scene_builder import build_scene
from tubesim.simulation.sorting import Sorter

_ROBOT = ("link", "hand", "left_finger", "right_finger")


class AuditedSorter(Sorter):
    """Sorter that records any contact other than the robot touching the held tube."""

    verbose = False

    def __init__(self, scene, configs):
        super().__init__(scene, configs)
        self.held = None
        self.collisions: set[tuple[str, str, str]] = set()
        m = self.model
        self.bodies = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(b)) or "world"
                       for b in m.geom_bodyid]
        self.on_step = self.audit

    def sort_tube(self, tube, slot):
        self.held = tube.body_name
        super().sort_tube(tube, slot)

    def audit(self):
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            a, b = self.bodies[contact.geom1], self.bodies[contact.geom2]
            robot_a, robot_b = a.startswith(_ROBOT), b.startswith(_ROBOT)
            if robot_a or robot_b:
                bad = (b if robot_a else a) != self.held
            else:
                bad = a.startswith("tube_") and b.startswith("tube_")
            if bad:
                self.collisions.add((self.held, *sorted((a, b))))


def run_seed(args: tuple[str, int]) -> dict:
    config_dir, seed = Path(args[0]), args[1]
    configs = copy.deepcopy(load_configs(config_dir))
    configs["seed"] = seed
    scene = build_scene(configs, config_dir)
    row = {"seed": seed, "tubes": len(scene.tube_placements), "sorted": 0,
           "collisions": 0, "mean_xy_mm": "", "max_xy_mm": "", "sec_per_tube": "", "error": ""}
    try:
        sorter = AuditedSorter(scene, configs)
        results = sorter.run()
        errors = [r["xy_mm"] for r in results]
        row.update(sorted=sum(r["ok"] for r in results), collisions=len(sorter.collisions),
                   mean_xy_mm=round(sum(errors) / len(errors), 3), max_xy_mm=max(errors),
                   sec_per_tube=round(sorter.data.time / len(results), 1))
    except Exception as exc:  # A failed seed is a result, not a crash.
        row["error"] = f"{type(exc).__name__}: {exc}"
    return row


def summarize(rows: list[dict]) -> str:
    done = [r for r in rows if not r["error"]]
    total, good = sum(r["tubes"] for r in rows), sum(r["sorted"] for r in rows)
    failed = [r["seed"] for r in rows if r["sorted"] != r["tubes"] or r["collisions"]]
    lines = [f"Runs: {len(rows)}",
             f"Tubes sorted: {good}/{total} ({100 * good / total:.1f}%)",
             f"Collisions: {sum(r['collisions'] for r in done)}"]
    if done:
        mean = sum(r["mean_xy_mm"] * r["tubes"] for r in done) / sum(r["tubes"] for r in done)
        lines += [f"Placement error: mean {mean:.3f} mm, worst {max(r['max_xy_mm'] for r in done)} mm",
                  f"Cycle time: {sum(r['sec_per_tube'] for r in done) / len(done):.1f} simulated s per tube"]
    lines.append(f"Failed seeds: {failed or 'none'}")
    return "\n".join(lines)


def run_benchmark(config_dir: Path, runs: int, out: Path = Path("outputs/benchmark.csv")) -> int:
    jobs = [(str(config_dir), seed) for seed in range(1, runs + 1)]
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(max_workers=max(1, (os.cpu_count() or 2) - 1)) as pool, \
            out.open("w", newline="") as handle:
        writer = None
        for row in pool.map(run_seed, jobs):
            rows.append(row)
            writer = writer or csv.DictWriter(handle, fieldnames=row.keys())
            if len(rows) == 1:
                writer.writeheader()
            writer.writerow(row)
            handle.flush()
            print(f"seed {row['seed']}: {row['sorted']}/{row['tubes']}", flush=True)
    text = summarize(rows)
    print(f"\n{text}\nSaved: {out}")
    return 0 if "Failed seeds: none" in text else 1
