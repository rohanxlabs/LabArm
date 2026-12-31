"""Launch the LabArm MuJoCo scene or run its headless smoke test."""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco

from tubesim.config import load_configs
from tubesim.model.scene_builder import build_scene
from tubesim.simulation.runtime import (
    _report_motion_result,
    run_headless,
    run_headless_motion_demo,
    run_viewer,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="LabArm MuJoCo laboratory simulation")
    parser.add_argument("--headless", action="store_true",
                        help="step the model without opening a viewer")
    parser.add_argument("--duration", type=float, default=2.0,
                        help="headless or viewer smoke-test duration in seconds")
    parser.add_argument("--viewer-smoke-test", action="store_true",
                        help="open and automatically close the viewer after duration")
    parser.add_argument("--motion-demo", action="store_true",
                        help="move above tube_00, hold, and return home")
    parser.add_argument("--sort", action="store_true",
                        help="sort all tubes into their category racks")
    parser.add_argument("--seed", type=int,
                        help="randomize tube count, slots and colours (use with --sort)")
    parser.add_argument("--benchmark", type=int, metavar="RUNS",
                        help="sort seeds 1..RUNS headless and write outputs/benchmark.csv")
    args = parser.parse_args()
    if args.benchmark is not None:
        if args.benchmark < 1:
            parser.error("--benchmark must be at least 1")
        from tubesim.simulation.benchmark import run_benchmark
        return run_benchmark(Path(__file__).resolve().parents[2] / "configs", args.benchmark)
    if args.seed is not None and not args.sort:
        parser.error("--seed requires --sort")
    if args.duration <= 0:
        parser.error("--duration must be positive")
    if args.motion_demo and args.viewer_smoke_test:
        parser.error("--motion-demo cannot be combined with --viewer-smoke-test")

    project_root = Path(__file__).resolve().parents[2]
    configs = load_configs(project_root / "configs")
    configs["seed"] = args.seed
    scene = build_scene(configs, project_root / "configs")
    model = scene.model
    free_tubes = sum(
        1 for item in scene.tube_placements
        if mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f"{item.body_name}_free"
        ) >= 0
    )
    print(
        f"Panda source: {scene.panda_xml}\n"
        f"Model: nq={model.nq} nv={model.nv} nu={model.nu} "
        f"bodies={model.nbody} geoms={model.ngeom}\n"
        f"Dynamic tubes: {len(scene.tube_placements)}; free joints: {free_tubes}",
        flush=True,
    )
    if args.sort:
        from tubesim.simulation.sorting import run_sort
        return run_sort(scene, configs, args.headless)
    if args.motion_demo and args.headless:
        _report_motion_result(run_headless_motion_demo(scene, configs))
        return 0
    if args.headless:
        result = run_headless(scene, configs, args.duration)
        print(
            f"Headless smoke: {result.steps} steps, {result.simulated_seconds:.3f} s; "
            f"initial contacts={result.contacts_at_reset}; deterministic reset={result.reset_deterministic}"
        )
        return 0
    run_viewer(
        scene,
        configs,
        args.duration if args.viewer_smoke_test else None,
        motion_demo=args.motion_demo,
    )
    if args.viewer_smoke_test:
        print(f"Viewer launch smoke completed for {args.duration:.3f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
