"""Approach, hold, and return-home motion with collision and tube-state checks."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable

import mink
import mujoco
import numpy as np

from tubesim.planning.ik import DifferentialIK, world_pose
from tubesim.planning.trajectory import interpolate_joints
from tubesim.robot.robot_state import arm_joint_ids, read_arm_state
from tubesim.simulation.runtime import reset_simulation


StepCallback = Callable[[], None]


@dataclass(frozen=True)
class MotionResult:
    """Measured outcome of the complete approach, hold, and home-return sequence."""

    target_position: tuple[float, float, float]
    position_error: float
    orientation_error: float
    home_joint_error: float
    max_tube_translation: float
    max_tube_orientation: float
    steps: int
    contact_events: tuple[str, ...]


def _rotation_error(actual: np.ndarray, target: np.ndarray) -> float:
    relative = target.T @ actual
    cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
    return math.acos(cosine)


def _tube_poses(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_names: tuple[str, ...],
) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    mujoco.mj_forward(model, data)
    poses: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for name in tube_names:
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        if body_id < 0:
            raise ValueError(f"missing dynamic tube body {name!r}")
        poses[name] = (data.xpos[body_id].copy(), data.xmat[body_id].reshape(3, 3).copy())
    return poses


def _geom_name(model: mujoco.MjModel, geom_id: int) -> str:
    geom = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or f"geom_{geom_id}"
    body_id = int(model.geom_bodyid[geom_id])
    body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or "world"
    return f"{body}/{geom}"


def _is_descendant(model: mujoco.MjModel, body_id: int, ancestor_id: int) -> bool:
    current = body_id
    while current > 0:
        if current == ancestor_id:
            return True
        current = int(model.body_parentid[current])
    return body_id == ancestor_id


def _unexpected_robot_contacts(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    robot_geom_ids: set[int],
) -> tuple[str, ...]:
    events: list[str] = []
    for index in range(data.ncon):
        contact = data.contact[index]
        first, second = int(contact.geom1), int(contact.geom2)
        first_robot, second_robot = first in robot_geom_ids, second in robot_geom_ids
        if not (first_robot or second_robot):
            continue
        category = "robot self-collision" if first_robot and second_robot else "robot-environment contact"
        events.append(f"{category}: {_geom_name(model, first)} <-> {_geom_name(model, second)}")
    return tuple(events)


def execute_motion_demo(
    scene: Any,
    configs: dict[str, dict[str, Any]],
    data: mujoco.MjData,
    step_callback: StepCallback | None = None,
) -> MotionResult:
    """Move above tube_00, hold, return home, and verify actual state and contacts."""
    model = scene.model
    robot_cfg = configs["robot"]
    demo_cfg = robot_cfg["motion_demo"]
    reset_simulation(scene, data, configs)
    home = np.asarray(robot_cfg["workspace"]["home_position"], dtype=float)
    initial_state = read_arm_state(model, data, robot_cfg["robot"]["end_effector_site"])
    if not np.allclose(initial_state.position, home, atol=1e-9):
        raise RuntimeError("motion demo did not start at configured Panda home")

    tube_name = str(demo_cfg["selected_tube"])
    placement = next((item for item in scene.tube_placements if item.body_name == tube_name), None)
    if placement is None:
        raise ValueError(f"selected motion-demo tube does not exist: {tube_name}")
    waypoint_config = demo_cfg["approach_waypoints"]
    if not waypoint_config:
        raise ValueError("motion demo requires at least one approach waypoint")
    waypoint_positions = [np.asarray(item["joint_positions"], dtype=float) for item in waypoint_config]
    if any(position.shape != (7,) for position in waypoint_positions):
        raise ValueError("each approach waypoint must contain seven arm joint positions")
    grasp_height = float(configs["gripper"]["v_groove_geometry"]["grasp_center_from_body_bottom"])
    final_tcp_height = float(waypoint_config[-1]["tcp_height_from_tube_body_bottom"])
    if not np.isclose(final_tcp_height, grasp_height + float(demo_cfg["approach_clearance"])):
        raise ValueError("last approach waypoint must match grasp height plus approach clearance")
    target_position = np.asarray(placement.position, dtype=float) + np.array(
        [0.0, 0.0, final_tcp_height]
    )
    target_rotation = np.asarray(demo_cfg["target_quaternion_wxyz"], dtype=float)
    target = world_pose(target_position, target_rotation)
    ik = DifferentialIK(model, configs)
    reference_data = mujoco.MjData(model)
    reference_base_qpos = data.qpos.copy()

    def reference_pose(arm_positions: np.ndarray) -> tuple[mink.SE3, np.ndarray]:
        reference_data.qpos[:] = reference_base_qpos
        for joint_id, position in zip(arm_joint_ids(model), arm_positions, strict=True):
            reference_data.qpos[model.jnt_qposadr[joint_id]] = position
        mujoco.mj_forward(model, reference_data)
        site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, ik.site_name)
        pose = mink.SE3.from_rotation_and_translation(
            mink.SO3.from_matrix(reference_data.site_xmat[site_id].reshape(3, 3)),
            reference_data.site_xpos[site_id].copy(),
        )
        return pose, reference_data.qpos.copy()

    approach_joint_reference = waypoint_positions[-1]
    reference_target, _ = reference_pose(approach_joint_reference)
    target_position_error = float(np.linalg.norm(reference_target.translation() - target_position))
    target_orientation_error = _rotation_error(
        reference_target.rotation().as_matrix(), target.rotation().as_matrix()
    )
    if (target_position_error > float(demo_cfg["position_tolerance"])
            or target_orientation_error > float(demo_cfg["orientation_tolerance"])):
        raise ValueError(
            "configured approach joint reference does not produce the configured TCP target"
        )
    for waypoint, joint_positions in zip(waypoint_config, waypoint_positions, strict=True):
        pose, _ = reference_pose(joint_positions)
        expected_position = np.asarray(placement.position, dtype=float) + np.array(
            [0.0, 0.0, float(waypoint["tcp_height_from_tube_body_bottom"])]
        )
        position_error = float(np.linalg.norm(pose.translation() - expected_position))
        orientation_error = _rotation_error(
            pose.rotation().as_matrix(), target.rotation().as_matrix()
        )
        if (position_error > float(demo_cfg["position_tolerance"])
                or orientation_error > float(demo_cfg["orientation_tolerance"])):
            raise ValueError("approach waypoint does not match its configured world TCP pose")
    tube_names = tuple(item.body_name for item in scene.tube_placements)
    tube_initial = _tube_poses(model, data, tube_names)
    root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link0")
    if root_id < 0:
        raise ValueError("compiled Panda model has no link0 body")
    robot_geom_ids = {
        geom_id
        for geom_id in range(model.ngeom)
        if _is_descendant(model, int(model.geom_bodyid[geom_id]), root_id)
    }
    contact_events: list[str] = []
    step_count = 0

    def step() -> None:
        nonlocal step_count
        if step_callback is None:
            mujoco.mj_step(model, data)
        else:
            step_callback()
        step_count += 1
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            raise RuntimeError("motion demo produced non-finite MuJoCo state")
        events = _unexpected_robot_contacts(model, data, robot_geom_ids)
        if events:
            contact_events.extend(events)
            raise RuntimeError("unexpected contact during motion: " + events[0])

    def move_joint_segment(start: np.ndarray, finish: np.ndarray, duration: float) -> None:
        segment_steps = max(1, math.ceil(float(duration) / ik.dt))
        for segment_index in range(1, segment_steps + 1):
            desired = interpolate_joints(start, finish, segment_index / segment_steps)
            desired_pose, posture = reference_pose(desired)
            ik.step(data, desired_pose, posture_target=posture)
            for _ in range(ik.simulation_substeps):
                step()

    path_positions = [home, *waypoint_positions]
    path_durations = [float(item["duration"]) for item in waypoint_config]
    for index, duration in enumerate(path_durations):
        move_joint_segment(path_positions[index], path_positions[index + 1], duration)
    target_rotation_matrix = target.rotation().as_matrix()

    def target_errors() -> tuple[float, float]:
        state = read_arm_state(model, data, ik.site_name)
        return (
            float(np.linalg.norm(state.tcp_position - target_position)),
            _rotation_error(state.tcp_rotation, target_rotation_matrix),
        )

    position_error, orientation_error = target_errors()
    timeout_steps = math.ceil(float(demo_cfg["convergence_timeout"]) / ik.dt)
    for _ in range(timeout_steps):
        if (position_error <= float(demo_cfg["position_tolerance"])
                and orientation_error <= float(demo_cfg["orientation_tolerance"])):
            break
        desired_pose, posture = reference_pose(approach_joint_reference)
        ik.step(data, desired_pose, posture_target=posture)
        for _ in range(ik.simulation_substeps):
            step()
        position_error, orientation_error = target_errors()
    if position_error > float(demo_cfg["position_tolerance"]):
        raise RuntimeError(f"TCP approach position error {position_error:.6f} m exceeds tolerance")
    if orientation_error > float(demo_cfg["orientation_tolerance"]):
        raise RuntimeError(f"TCP approach orientation error {orientation_error:.6f} rad exceeds tolerance")

    hold_steps = math.ceil(float(demo_cfg["hold_duration"]) / ik.dt)
    for _ in range(hold_steps):
        desired_pose, posture = reference_pose(approach_joint_reference)
        ik.step(data, desired_pose, posture_target=posture)
        for _ in range(ik.simulation_substeps):
            step()

    for index in range(len(path_durations) - 1, -1, -1):
        move_joint_segment(path_positions[index + 1], path_positions[index], path_durations[index])
    home_pose, home_posture = reference_pose(home)
    settle_steps = math.ceil(float(demo_cfg["return_settle_duration"]) / ik.dt)
    for _ in range(settle_steps):
        final_state = read_arm_state(model, data, ik.site_name)
        if float(np.max(np.abs(final_state.position - home))) <= float(
            demo_cfg["home_joint_tolerance"]
        ):
            break
        ik.step(data, home_pose, posture_target=home_posture)
        for _ in range(ik.simulation_substeps):
            step()

    final_state = read_arm_state(model, data, ik.site_name)
    home_error = float(np.max(np.abs(final_state.position - home)))
    if home_error > float(demo_cfg["home_joint_tolerance"]):
        raise RuntimeError(f"home joint error {home_error:.6f} rad exceeds tolerance")
    tube_final = _tube_poses(model, data, tube_names)
    translations = [
        float(np.linalg.norm(tube_final[name][0] - tube_initial[name][0])) for name in tube_names
    ]
    rotations = [
        _rotation_error(tube_final[name][1], tube_initial[name][1]) for name in tube_names
    ]
    max_translation, max_orientation = max(translations, default=0.0), max(rotations, default=0.0)
    if max_translation > float(demo_cfg["tube_translation_tolerance"]):
        raise RuntimeError(f"tube translation {max_translation:.9g} m exceeds tolerance")
    if max_orientation > float(demo_cfg["tube_orientation_tolerance"]):
        raise RuntimeError(f"tube orientation change {max_orientation:.9g} rad exceeds tolerance")
    return MotionResult(
        target_position=tuple(float(value) for value in target_position),
        position_error=position_error,
        orientation_error=orientation_error,
        home_joint_error=home_error,
        max_tube_translation=max_translation,
        max_tube_orientation=max_orientation,
        steps=step_count,
        contact_events=tuple(contact_events),
    )
