"""Deterministic state initialization and headless/interactive simulation loops."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any

import mujoco
import mujoco.viewer
import numpy as np

from tubesim.model.scene_builder import SceneBundle
from tubesim.model.tube import initialize_state


@dataclass(frozen=True)
class SmokeResult:
    steps: int
    simulated_seconds: float
    contacts_at_reset: int
    reset_deterministic: bool


def reset_simulation(scene: SceneBundle, data: mujoco.MjData,
                     configs: dict[str, dict[str, Any]]) -> None:
    """Restore Panda home, open fingers, and all tubes to deterministic rack poses."""
    initialize_state(scene.model, data, configs, scene.tube_placements)


def _tube_rack_contacts_are_valid(model: mujoco.MjModel, data: mujoco.MjData) -> bool:
    for contact_index in range(data.ncon):
        contact = data.contact[contact_index]
        body_ids = (model.geom_bodyid[contact.geom1], model.geom_bodyid[contact.geom2])
        names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(body_id))
                 for body_id in body_ids]
        if (any(name and name.startswith("tube_") for name in names)
                and any(name and name.startswith(("input_rack", "output_")) for name in names)):
            if contact.dist < -1e-6:
                return False
    return True


def run_headless(scene: SceneBundle, configs: dict[str, dict[str, Any]],
                 duration: float = 2.0) -> SmokeResult:
    """Advance the model and verify finite state plus deterministic reset."""
    if duration <= 0:
        raise ValueError("duration must be positive")
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    initial_qpos = data.qpos.copy()
    contacts = int(data.ncon)
    if not _tube_rack_contacts_are_valid(model, data):
        raise RuntimeError("initial tube/rack contacts contain interpenetration")
    steps = math.ceil(duration / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            raise RuntimeError("simulation state became non-finite")
    elapsed = float(data.time)
    reset_simulation(scene, data, configs)
    deterministic = bool(np.array_equal(initial_qpos, data.qpos)) and data.time == 0.0
    if not deterministic:
        raise RuntimeError("reset did not restore the exact initial state")
    return SmokeResult(steps, elapsed, contacts, deterministic)


def run_headless_motion_demo(scene: SceneBundle,
                             configs: dict[str, dict[str, Any]]):
    """Run the complete approach/hold/home demonstration without a viewer."""
    from tubesim.simulation.motion import execute_motion_demo

    data = mujoco.MjData(scene.model)
    return execute_motion_demo(scene, configs, data)


def _report_motion_result(result: Any) -> None:
    print(
        f"Motion demo: target={result.target_position}; steps={result.steps}\n"
        f"TCP error: position={result.position_error:.6g} m, "
        f"orientation={result.orientation_error:.6g} rad\n"
        f"Return-home max joint error={result.home_joint_error:.6g} rad\n"
        f"Tube max change: translation={result.max_tube_translation:.6g} m, "
        f"orientation={result.max_tube_orientation:.6g} rad\n"
        f"Unexpected contact events={len(result.contact_events)}"
    )


def run_viewer(scene: SceneBundle, configs: dict[str, dict[str, Any]],
               duration: float | None = None, motion_demo: bool = False) -> None:
    """Open the passive MuJoCo viewer; press R to reset or close the window to exit."""
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    reset_requested = threading.Event()

    def key_callback(keycode: int) -> None:
        if keycode in (ord("R"), ord("r")):
            reset_requested.set()

    rendering = configs["simulation"]["rendering"]["camera"]
    start = time.monotonic()
    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        viewer.cam.lookat[:] = rendering["target"]
        viewer.cam.distance = rendering["distance"]
        viewer.cam.elevation = rendering["elevation"]
        viewer.cam.azimuth = rendering["azimuth"]
        if motion_demo:
            from tubesim.simulation.motion import execute_motion_demo

            render_fps = float(configs["simulation"]["rendering"]["fps"])
            sync_interval = max(1, round(1.0 / (render_fps * model.opt.timestep)))
            simulated_steps = 0

            def step_and_render() -> None:
                nonlocal simulated_steps
                with viewer.lock():
                    mujoco.mj_step(model, data)
                simulated_steps += 1
                if simulated_steps % sync_interval == 0:
                    viewer.sync()

            print("Viewer motion demo running: approach, hold, then return home", flush=True)
            result = execute_motion_demo(scene, configs, data, step_and_render)
            viewer.sync()
            _report_motion_result(result)
            return
        while viewer.is_running():
            tick = time.monotonic()
            if reset_requested.is_set():
                reset_simulation(scene, data, configs)
                reset_requested.clear()
            with viewer.lock():
                mujoco.mj_step(model, data)
            viewer.sync()
            if duration is not None and time.monotonic() - start >= duration:
                break
            time.sleep(max(0.0, model.opt.timestep - (time.monotonic() - tick)))
