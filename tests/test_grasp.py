"""Headless MuJoCo gripper closure and single-tube grasp demonstration."""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import mink
import numpy as np
import pytest

from tubesim.config import load_configs
from tubesim.gripper.contact_monitor import get_gripper_contacts, tube_geom_ids
from tubesim.gripper.controller import set_gripper_position
from tubesim.gripper.grasp_monitor import is_grasp_stable
from tubesim.model.scene_builder import SceneBundle, build_scene
from tubesim.planning.ik import DifferentialIK, world_pose
from tubesim.planning.trajectory import minimum_jerk_fraction
from tubesim.robot.robot_state import arm_joint_ids
from tubesim.robot.arm_controller import set_arm_position_targets
from tubesim.simulation.runtime import reset_simulation


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def scene_and_configs() -> tuple[SceneBundle, dict]:
    configs = load_configs(ROOT / "configs")
    return build_scene(configs, ROOT / "configs"), configs


def _rotation_error(actual: np.ndarray, target: np.ndarray) -> float:
    relative = target.T @ actual
    cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
    return float(np.arccos(cosine))


def _multiply_quaternions_wxyz(first: np.ndarray, second: np.ndarray) -> np.ndarray:
    scalar = first[0] * second[0] - np.dot(first[1:], second[1:])
    vector = (
        first[0] * second[1:]
        + second[0] * first[1:]
        + np.cross(first[1:], second[1:])
    )
    result = np.concatenate(([scalar], vector))
    return result / np.linalg.norm(result)


def _solve_reference(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    ik: DifferentialIK,
    position: np.ndarray,
    quaternion: np.ndarray,
) -> np.ndarray:
    target = world_pose(position, quaternion)
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, ik.site_name)
    for _ in range(1200):
        result = ik.step(data, target)
        for joint_id, joint_target in zip(
            arm_joint_ids(model), result.arm_targets, strict=True
        ):
            data.qpos[model.jnt_qposadr[joint_id]] = joint_target
        mujoco.mj_forward(model, data)
        position_error = float(np.linalg.norm(data.site_xpos[site_id] - position))
        orientation_error = _rotation_error(
            data.site_xmat[site_id].reshape(3, 3),
            target.rotation().as_matrix(),
        )
        if position_error <= 1e-5 and orientation_error <= 1e-4:
            return data.qpos.copy()
    raise AssertionError(
        f"grasp IK did not converge: position={position_error:.6g} m, "
        f"orientation={orientation_error:.6g} rad"
    )


def _is_robot_geom(model: mujoco.MjModel, geom_id: int, root_id: int) -> bool:
    body_id = int(model.geom_bodyid[geom_id])
    while body_id > 0:
        if body_id == root_id:
            return True
        body_id = int(model.body_parentid[body_id])
    return body_id == root_id


def _geom_name(model: mujoco.MjModel, geom_id: int) -> str:
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or f"geom_{geom_id}"


def _tube_slot_wall_clearances(
    tube_origin: np.ndarray,
    tube_rotation: np.ndarray,
    slot_center_xy: np.ndarray,
    wall_bottom_z: float,
    wall_top_z: float,
    opening_width: float,
    tube_radius: float,
) -> dict[str, float]:
    """Estimate tube-envelope clearance to each square guide wall over its depth."""
    axis = tube_rotation[:, 2]
    if abs(float(axis[2])) < 1e-8:
        raise ValueError("tube axis must have a vertical component to enter a rack slot")
    if wall_top_z <= wall_bottom_z or opening_width <= 0.0 or tube_radius <= 0.0:
        raise ValueError("slot wall and tube dimensions must be positive")

    centerline_offsets = [
        tube_origin[:2]
        + axis[:2] * ((height - tube_origin[2]) / axis[2])
        - slot_center_xy
        for height in (wall_bottom_z, wall_top_z)
    ]
    half_width = opening_width / 2.0
    projected_radius = [
        tube_radius * math.sqrt(1.0 + (axis[index] / axis[2]) ** 2)
        for index in range(2)
    ]
    return {
        "-x": min(
            half_width + offset[0] - projected_radius[0]
            for offset in centerline_offsets
        ),
        "+x": min(
            half_width - offset[0] - projected_radius[0]
            for offset in centerline_offsets
        ),
        "-y": min(
            half_width + offset[1] - projected_radius[1]
            for offset in centerline_offsets
        ),
        "+y": min(
            half_width - offset[1] - projected_radius[1]
            for offset in centerline_offsets
        ),
    }


def test_tube_slot_wall_clearances_centered_vertical_tube():
    clearances = _tube_slot_wall_clearances(
        np.array([0.0, 0.0, 0.0]),
        np.eye(3),
        np.array([0.0, 0.0]),
        wall_bottom_z=0.0,
        wall_top_z=0.045,
        opening_width=0.016,
        tube_radius=0.0065,
    )

    assert clearances == pytest.approx(
        {"-x": 0.0015, "+x": 0.0015, "-y": 0.0015, "+y": 0.0015}
    )


def test_tube_slot_wall_clearances_tracks_offset_and_tilt():
    angle = math.radians(1.0)
    rotation = np.array(
        [
            [math.cos(angle), 0.0, math.sin(angle)],
            [0.0, 1.0, 0.0],
            [-math.sin(angle), 0.0, math.cos(angle)],
        ]
    )
    clearances = _tube_slot_wall_clearances(
        np.array([0.001, 0.0, 0.0]),
        rotation,
        np.array([0.0, 0.0]),
        wall_bottom_z=0.0,
        wall_top_z=0.045,
        opening_width=0.016,
        tube_radius=0.0065,
    )

    assert clearances["+x"] < clearances["-x"]
    assert clearances["+x"] < 0.0015
    assert clearances["-y"] == pytest.approx(0.0015)
    assert clearances["+y"] == pytest.approx(0.0015)


def test_headless_single_tube_grasp_closes_holds_and_lifts(
    scene_and_configs, record_property
):
    """Pick, transport, place, and release one tube in its matching output rack."""
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reference_data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    reset_simulation(scene, reference_data, configs)
    ik = DifferentialIK(model, configs)
    robot_cfg = configs["robot"]
    grasp_cfg = robot_cfg["grasp_approach"]
    pickup_offsets = np.asarray(grasp_cfg["pickup_lift_tcp_offsets"], dtype=float)
    assert pickup_offsets.shape == (2,)
    assert pickup_offsets[0] > 0.0 and pickup_offsets[1] > pickup_offsets[0]
    gripper_cfg = configs["gripper"]
    actuation = gripper_cfg["actuation"]
    monitoring = gripper_cfg["grasp_monitoring"]
    motion_cfg = robot_cfg["motion_demo"]
    tube = next(
        item
        for item in scene.tube_placements
        if item.body_name == motion_cfg["selected_tube"]
    )
    tube_body_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, tube.body_name
    )
    tube_geom_set = set(tube_geom_ids(model, tube_body_id))
    tube_cap_geom_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_GEOM, f"{tube.body_name}_cap_geom"
    )
    v_contact_geom_names = {
        _geom_name(model, geom_id)
        for geom_id in range(model.ngeom)
        if _geom_name(model, geom_id).startswith(
            ("left_finger_v_contact_", "right_finger_v_contact_")
        )
    }
    rack_body_ids = set()
    for body_id in range(model.nbody):
        body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if body_name == "input_rack" or (
            body_name is not None and body_name.startswith("output_")
        ):
            rack_body_ids.add(body_id)
    tube_body_geom_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_GEOM, f"{tube.body_name}_body_geom"
    )
    assert tube_body_geom_id >= 0

    grasp_position = np.asarray(tube.position) + np.array(
        [0.0, 0.0, gripper_cfg["v_groove_geometry"]["grasp_center_from_body_bottom"]]
    )
    grasp_quaternion = np.asarray(grasp_cfg["target_quaternion_wxyz"], dtype=float)
    tracking = grasp_cfg["tracking_compensation"]
    position_compensation = np.asarray(
        tracking["translation_world"], dtype=float
    )
    command_position = grasp_position + position_compensation
    command_quaternion = _multiply_quaternions_wxyz(
        grasp_quaternion,
        np.asarray(
            tracking["rotation_target_local_quaternion_wxyz"], dtype=float
        ),
    )
    high_position = grasp_position + np.array(
        [0.0, 0.0, float(motion_cfg["approach_clearance"])]
    )
    high_reference = _solve_reference(
        model, reference_data, ik, high_position, grasp_quaternion
    )
    resolution = float(grasp_cfg["path_resolution"])
    sample_count = int(
        math.ceil(float(motion_cfg["approach_clearance"]) / resolution)
    )
    desired_heights = np.linspace(
        high_position[2], grasp_position[2], sample_count + 1
    )[1:]
    approach_references: list[tuple[np.ndarray, np.ndarray, mink.SE3]] = []
    for desired_height in desired_heights:
        desired_position = np.array(
            [grasp_position[0], grasp_position[1], desired_height]
        )
        waypoint_command = desired_position + np.asarray(
            tracking["translation_world"], dtype=float
        )
        waypoint_pose = world_pose(waypoint_command, command_quaternion)
        waypoint_reference = _solve_reference(
            model,
            reference_data,
            ik,
            waypoint_command,
            command_quaternion,
        )
        approach_references.append(
            (desired_position, waypoint_reference, waypoint_pose)
        )

    active_reference = high_reference
    active_pose = world_pose(high_position, grasp_quaternion)
    active_desired_position = high_position.copy()
    arm_ids = arm_joint_ids(model)
    for joint_id in arm_ids:
        address = int(model.jnt_qposadr[joint_id])
        data.qpos[address] = high_reference[address]
    set_arm_position_targets(
        model,
        data,
        np.asarray(
            [high_reference[model.jnt_qposadr[joint_id]] for joint_id in arm_ids]
        ),
        joint_limit_buffer=float(
            robot_cfg["inverse_kinematics"]["joint_limit_buffer"]
        ),
    )
    mujoco.mj_forward(model, data)

    finger_joint_ids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        for name in ("finger_joint1", "finger_joint2")
    ]
    initial_finger_positions = np.asarray(
        [data.qpos[model.jnt_qposadr[joint_id]] for joint_id in finger_joint_ids]
    )
    finger_dofs = [int(model.jnt_dofadr[joint_id]) for joint_id in finger_joint_ids]
    root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link0")
    actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "actuator8"
    )
    assert model.jnt_type[
        mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f"{tube.body_name}_free"
        )
    ] == mujoco.mjtJoint.mjJNT_FREE
    assert model.neq == 1
    for placement in scene.tube_placements:
        free_joint_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f"{placement.body_name}_free"
        )
        assert free_joint_id >= 0
        assert model.jnt_type[free_joint_id] == mujoco.mjtJoint.mjJNT_FREE

    tube_body_ids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, placement.body_name)
        for placement in scene.tube_placements
    ]
    target_tube_index = scene.tube_placements.index(tube)
    initial_tube_positions = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    initial_tube_rotations = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, ik.site_name)
    target_rotation = world_pose(
        [0.0, 0.0, 0.0], grasp_quaternion
    ).rotation().as_matrix()
    velocity_limit = float(actuation["velocity"])
    force_limit = float(monitoring["max_safe_force"])
    min_contact_force = float(monitoring["min_contact_force"])
    timestep = float(model.opt.timestep)
    control_updates_per_step = ik.simulation_substeps
    step_count = 0
    max_finger_velocity = 0.0
    max_actuator_force = 0.0
    max_contact_force = 0.0
    max_tcp_position_error = 0.0
    max_tcp_orientation_error = 0.0
    max_tube_translation = np.zeros(len(tube_body_ids))
    max_tube_rotation = np.zeros(len(tube_body_ids))
    max_approach_translation = np.zeros(len(tube_body_ids))
    max_approach_rotation = np.zeros(len(tube_body_ids))
    max_closure_translation = np.zeros(len(tube_body_ids))
    max_closure_rotation = np.zeros(len(tube_body_ids))
    max_hold_translation = np.zeros(len(tube_body_ids))
    max_hold_rotation = np.zeros(len(tube_body_ids))
    max_initial_lift_translation = np.zeros(len(tube_body_ids))
    max_initial_lift_rotation = np.zeros(len(tube_body_ids))
    max_suspended_hold_translation = np.zeros(len(tube_body_ids))
    max_suspended_hold_rotation = np.zeros(len(tube_body_ids))
    max_stable_hold_translation = np.zeros(len(tube_body_ids))
    max_stable_hold_rotation = np.zeros(len(tube_body_ids))
    max_followthrough_relative_displacement = 0.0
    max_followthrough_relative_rotation = 0.0
    max_suspended_relative_displacement = 0.0
    max_suspended_relative_rotation = 0.0
    max_suspended_seating_relative_displacement = 0.0
    max_stable_relative_displacement = 0.0
    max_stable_relative_rotation = 0.0
    max_transport_relative_displacement = 0.0
    max_transport_relative_rotation = 0.0
    max_transport_world_rotation = 0.0
    transport_stage_min_force = {
        label: {"left_finger": float("inf"), "right_finger": float("inf")}
        for label in ("transport_raise", "transport_horizontal", "transport_hold")
    }
    tube_positions_before_close = initial_tube_positions.copy()
    tube_rotations_before_close = initial_tube_rotations.copy()
    tube_positions_before_hold = initial_tube_positions.copy()
    tube_rotations_before_hold = initial_tube_rotations.copy()
    tube_positions_before_lift = initial_tube_positions.copy()
    tube_rotations_before_lift = initial_tube_rotations.copy()
    tube_positions_before_followthrough = initial_tube_positions.copy()
    tube_rotations_before_followthrough = initial_tube_rotations.copy()
    tube_positions_before_suspended_hold = initial_tube_positions.copy()
    tube_rotations_before_suspended_hold = initial_tube_rotations.copy()
    tube_positions_before_stable_hold = initial_tube_positions.copy()
    tube_rotations_before_stable_hold = initial_tube_rotations.copy()
    relative_tube_position_before_followthrough = np.zeros(3)
    relative_tube_position_before_suspended_hold = np.zeros(3)
    relative_tube_position_before_suspended_seating = np.zeros(3)
    relative_tube_position_before_stable_hold = np.zeros(3)
    relative_tube_position_before_transport = np.zeros(3)
    relative_tube_rotation_before_transport = np.eye(3)
    tube_rotation_before_transport = np.eye(3)
    placement_support_geom_id = -1
    placement_rack_body_id = -1
    placement_support_contacts: list[tuple[float, str, str, float, float]] = []
    placement_rack_contacts: list[tuple[float, str, str, float]] = []
    placement_unexpected_contacts: list[tuple[float, str, str, float]] = []
    placement_post_release_contacts: list[tuple[str, float, str, str]] = []
    placement_alignment_moves: list[tuple[float, float]] = []
    placement_alignment_correction = np.zeros(2)
    placement_clearances_before_lower: dict[str, float] = {}
    placement_clearances_after_release: dict[str, float] = {}
    placement_relative_position_before_lower = np.zeros(3)
    placement_relative_rotation_before_lower = np.eye(3)
    placement_max_relative_displacement = 0.0
    placement_max_relative_rotation = 0.0
    placement_post_release_motion = 0.0
    placement_retract_tube_motion = 0.0
    placement_tube_origin_before_release = np.zeros(3)
    placement_tube_origin_after_settle = np.zeros(3)
    placement_tube_origin_after_retract = np.zeros(3)
    placement_tcp_position_before_retract = np.zeros(3)
    placement_tcp_position_after_retract = np.zeros(3)
    placement_remaining_gripper_contacts = ()
    placement_free_joint_preserved = False
    placement_opening_sufficient = False
    placement_measured_opening = 0.0
    placement_grasp_stable_at_support = False
    transport_grasp_stable = False
    transport_tcp_final_position_error = 0.0
    transport_tcp_final_orientation_error = 0.0
    transport_tube_position_error = 0.0
    suspended_hold_rack_contacts: list[tuple[str, str, float]] = []
    tube_neighbour_contacts: list[tuple[float, str, str, float]] = []
    finger_limits_respected = True
    min_robot_candidate_distance = float("inf")
    robot_candidate_count = 0
    unexpected_contacts: list[tuple[float, str, str, float]] = []
    cap_contact_events: list[tuple[str, float, str, str, float, float]] = []
    expected_cap_contact_stages = {
        "suspended_seating",
        "suspended_stable",
        "transport_raise",
        "transport_horizontal",
        "transport_hold",
        "placement_align",
        "placement_align_settle",
        "placement_lower",
        "placement_support_settle",
        "placement_open",
        "placement_release_settle",
    }
    placement_contact_stages = {
        "placement_align",
        "placement_align_settle",
        "placement_lower",
        "placement_support_settle",
        "placement_open",
        "placement_release_settle",
        "placement_retract",
    }
    seen_v_faces: set[str] = set()
    min_hold_force = {"left_finger": float("inf"), "right_finger": float("inf")}
    min_suspended_hold_force = {
        "left_finger": float("inf"),
        "right_finger": float("inf"),
    }
    min_followthrough_force = {
        "left_finger": float("inf"),
        "right_finger": float("inf"),
    }
    min_transport_force = {
        "left_finger": float("inf"),
        "right_finger": float("inf"),
    }

    def tube_rack_contacts() -> list[tuple[str, str, float]]:
        contacts = []
        for contact_index in range(data.ncon):
            contact = data.contact[contact_index]
            body_ids = (
                int(model.geom_bodyid[contact.geom1]),
                int(model.geom_bodyid[contact.geom2]),
            )
            if tube_body_id not in body_ids:
                continue
            rack_body_id = body_ids[1] if body_ids[0] == tube_body_id else body_ids[0]
            if rack_body_id in rack_body_ids:
                contacts.append(
                    (
                        _geom_name(model, int(contact.geom1)),
                        _geom_name(model, int(contact.geom2)),
                        float(contact.dist),
                    )
                )
        return contacts

    def tube_neighbour_contacts_at_step() -> list[tuple[float, str, str, float]]:
        contacts = []
        for contact_index in range(data.ncon):
            contact = data.contact[contact_index]
            if contact.dist > 0.0:
                continue
            body_ids = (
                int(model.geom_bodyid[contact.geom1]),
                int(model.geom_bodyid[contact.geom2]),
            )
            if tube_body_id not in body_ids:
                continue
            other_body_id = (
                body_ids[1] if body_ids[0] == tube_body_id else body_ids[0]
            )
            if other_body_id not in tube_body_ids or other_body_id == tube_body_id:
                continue
            contacts.append(
                (
                    float(data.time),
                    _geom_name(model, int(contact.geom1)),
                    _geom_name(model, int(contact.geom2)),
                    float(contact.dist),
                )
            )
        return contacts

    def advance(label: str) -> dict[str, float]:
        nonlocal step_count, max_finger_velocity, max_actuator_force
        nonlocal max_contact_force, max_tcp_position_error
        nonlocal max_tcp_orientation_error, robot_candidate_count
        nonlocal min_robot_candidate_distance
        nonlocal max_followthrough_relative_displacement
        nonlocal max_followthrough_relative_rotation
        nonlocal max_suspended_relative_displacement
        nonlocal max_suspended_relative_rotation
        nonlocal max_suspended_seating_relative_displacement
        nonlocal max_stable_relative_displacement
        nonlocal max_stable_relative_rotation
        nonlocal max_transport_relative_displacement
        nonlocal max_transport_relative_rotation
        nonlocal max_transport_world_rotation
        nonlocal placement_max_relative_displacement
        nonlocal placement_max_relative_rotation
        nonlocal finger_limits_respected
        if step_count % control_updates_per_step == 0:
            ik.step(data, active_pose, posture_target=active_reference)
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        step_count += 1

        for dof in finger_dofs:
            max_finger_velocity = max(
                max_finger_velocity, abs(float(data.qvel[dof]))
            )
        for joint_id in finger_joint_ids:
            low, high = model.jnt_range[joint_id]
            position = data.qpos[model.jnt_qposadr[joint_id]]
            if position < low - 1e-8 or position > high + 1e-8:
                finger_limits_respected = False
        max_actuator_force = max(
            max_actuator_force, abs(float(data.actuator_force[actuator_id]))
        )
        max_tcp_position_error = max(
            max_tcp_position_error,
            float(np.linalg.norm(data.site_xpos[site_id] - active_desired_position)),
        )
        max_tcp_orientation_error = max(
            max_tcp_orientation_error,
            _rotation_error(
                data.site_xmat[site_id].reshape(3, 3), target_rotation
            ),
        )

        step_finger_force = {"left_finger": 0.0, "right_finger": 0.0}
        contacts = get_gripper_contacts(model, data, tuple(tube_geom_set))
        if label in ("placement_release_settle", "placement_retract"):
            placement_post_release_contacts.extend(
                (label, float(data.time), contact.finger_name, contact.tube_geom)
                for contact in contacts
            )
        for contact in contacts:
            max_contact_force = max(max_contact_force, contact.normal_force)
            if (
                contact.tube_geom == f"{tube.body_name}_cap_geom"
                and contact.finger_geom in v_contact_geom_names
            ):
                cap_contact_events.append(
                    (
                        label,
                        float(data.time),
                        contact.finger_geom,
                        contact.tube_geom,
                        contact.distance,
                        contact.normal_force,
                    )
                )
            if (
                contact.tube_geom == f"{tube.body_name}_body_geom"
                and contact.finger_geom.startswith(
                    f"{contact.finger_name}_v_contact_"
                )
            ):
                seen_v_faces.add(contact.finger_geom)
                step_finger_force[contact.finger_name] += contact.normal_force

        for contact_id in range(data.ncon):
            contact = data.contact[contact_id]
            geom1, geom2 = int(contact.geom1), int(contact.geom2)
            robot1 = _is_robot_geom(model, geom1, root_id)
            robot2 = _is_robot_geom(model, geom2, root_id)
            if not (robot1 or robot2):
                continue
            robot_candidate_count += 1
            min_robot_candidate_distance = min(
                min_robot_candidate_distance, float(contact.dist)
            )
            if contact.dist > 0.0:
                continue

            name1, name2 = _geom_name(model, geom1), _geom_name(model, geom2)
            pair = {geom1, geom2}
            target_v_contact = (
                tube_body_geom_id in pair
                and any(
                    _geom_name(model, geom_id) in v_contact_geom_names
                    for geom_id in pair
                    if geom_id != tube_body_geom_id
                )
            )
            target_cap_v_contact = (
                tube_cap_geom_id in pair
                and any(
                    _geom_name(model, geom_id) in v_contact_geom_names
                    for geom_id in pair
                    if geom_id != tube_cap_geom_id
                )
            )
            expected_cap_v_contact = (
                target_cap_v_contact and label in expected_cap_contact_stages
            )
            if not target_v_contact and not expected_cap_v_contact:
                unexpected_contacts.append(
                    (float(data.time), name1, name2, float(contact.dist))
                )

        tube_neighbour_contacts.extend(tube_neighbour_contacts_at_step())
        if label in placement_contact_stages:
            for contact_index in range(data.ncon):
                contact = data.contact[contact_index]
                if contact.dist > 0.0:
                    continue
                geom1, geom2 = int(contact.geom1), int(contact.geom2)
                if tube_body_geom_id not in (geom1, geom2) and tube_cap_geom_id not in (
                    geom1,
                    geom2,
                ):
                    continue
                tube_geom = (
                    geom1
                    if geom1 in tube_geom_set
                    else geom2
                )
                other_geom = geom2 if tube_geom == geom1 else geom1
                other_body = int(model.geom_bodyid[other_geom])
                first_name = _geom_name(model, geom1)
                second_name = _geom_name(model, geom2)
                if other_body == placement_rack_body_id:
                    placement_rack_contacts.append(
                        (float(data.time), first_name, second_name, float(contact.dist))
                    )
                    if (
                        tube_geom == tube_body_geom_id
                        and other_geom == placement_support_geom_id
                    ):
                        wrench = np.zeros(6)
                        mujoco.mj_contactForce(model, data, contact_index, wrench)
                        placement_support_contacts.append(
                            (
                                float(data.time),
                                first_name,
                                second_name,
                                float(contact.dist),
                                abs(float(wrench[0])),
                            )
                        )
                elif _is_robot_geom(model, other_geom, root_id):
                    other_name = _geom_name(model, other_geom)
                    if label == "placement_retract" or not other_name.split(
                        "/"
                    )[-1].startswith(
                        ("left_finger_v_contact_", "right_finger_v_contact_")
                    ):
                        placement_unexpected_contacts.append(
                            (float(data.time), first_name, second_name, float(contact.dist))
                        )
                else:
                    placement_unexpected_contacts.append(
                        (float(data.time), first_name, second_name, float(contact.dist))
                    )

        for index, body_id in enumerate(tube_body_ids):
            position = data.xpos[body_id]
            rotation = data.xmat[body_id].reshape(3, 3)
            max_tube_translation[index] = max(
                max_tube_translation[index],
                float(np.linalg.norm(position - initial_tube_positions[index])),
            )
            max_tube_rotation[index] = max(
                max_tube_rotation[index],
                _rotation_error(
                    rotation, initial_tube_rotations[index]
                ),
            )
            if label in ("approach", "preclose"):
                max_approach_translation[index] = max(
                    max_approach_translation[index],
                    float(np.linalg.norm(position - initial_tube_positions[index])),
                )
                max_approach_rotation[index] = max(
                    max_approach_rotation[index],
                    _rotation_error(rotation, initial_tube_rotations[index]),
                )
            elif label in ("close", "settle"):
                max_closure_translation[index] = max(
                    max_closure_translation[index],
                    float(np.linalg.norm(position - tube_positions_before_close[index])),
                )
                max_closure_rotation[index] = max(
                    max_closure_rotation[index],
                    _rotation_error(rotation, tube_rotations_before_close[index]),
                )
            elif label == "hold":
                max_hold_translation[index] = max(
                    max_hold_translation[index],
                    float(np.linalg.norm(position - tube_positions_before_hold[index])),
                )
                max_hold_rotation[index] = max(
                    max_hold_rotation[index],
                    _rotation_error(rotation, tube_rotations_before_hold[index]),
                )
            if label in ("lift_initial", "lift_settle"):
                max_initial_lift_translation[index] = max(
                    max_initial_lift_translation[index],
                    float(np.linalg.norm(position - tube_positions_before_lift[index])),
                )
                max_initial_lift_rotation[index] = max(
                    max_initial_lift_rotation[index],
                    _rotation_error(rotation, tube_rotations_before_lift[index]),
                )
            if label in ("suspended_seating", "suspended_stable"):
                max_suspended_hold_translation[index] = max(
                    max_suspended_hold_translation[index],
                    float(
                        np.linalg.norm(
                            position - tube_positions_before_suspended_hold[index]
                        )
                    ),
                )
                max_suspended_hold_rotation[index] = max(
                    max_suspended_hold_rotation[index],
                    _rotation_error(
                        rotation, tube_rotations_before_suspended_hold[index]
                    ),
                )
            if label == "suspended_stable":
                max_stable_hold_translation[index] = max(
                    max_stable_hold_translation[index],
                    float(np.linalg.norm(position - tube_positions_before_stable_hold[index])),
                )
                max_stable_hold_rotation[index] = max(
                    max_stable_hold_rotation[index],
                    _rotation_error(
                        rotation, tube_rotations_before_stable_hold[index]
                    ),
                )
        if label in ("hold", "suspended_seating", "suspended_stable"):
            for finger_name in min_hold_force:
                min_hold_force[finger_name] = min(
                    min_hold_force[finger_name], step_finger_force[finger_name]
                )
        if label in (
            "lift_followthrough",
            "pickup_settle",
            "suspended_seating",
            "suspended_stable",
        ):
            for finger_name in min_followthrough_force:
                min_followthrough_force[finger_name] = min(
                    min_followthrough_force[finger_name],
                    step_finger_force[finger_name],
                )
        if label in ("suspended_seating", "suspended_stable"):
            for finger_name in min_suspended_hold_force:
                min_suspended_hold_force[finger_name] = min(
                    min_suspended_hold_force[finger_name],
                    step_finger_force[finger_name],
                )
            suspended_hold_rack_contacts.extend(tube_rack_contacts())
            current_relative_position = (
                data.xpos[tube_body_id] - data.site_xpos[site_id]
            )
            max_suspended_relative_displacement = max(
                max_suspended_relative_displacement,
                float(
                    np.linalg.norm(
                        current_relative_position
                        - relative_tube_position_before_suspended_hold
                    )
                ),
            )
            if label == "suspended_seating":
                max_suspended_seating_relative_displacement = max(
                    max_suspended_seating_relative_displacement,
                    float(
                        np.linalg.norm(
                            current_relative_position
                            - relative_tube_position_before_suspended_seating
                        )
                    ),
                )
            max_suspended_relative_rotation = max(
                max_suspended_relative_rotation,
                _rotation_error(
                    data.xmat[tube_body_id].reshape(3, 3),
                    tube_rotations_before_suspended_hold[target_tube_index],
                ),
            )
            if label == "suspended_stable":
                max_stable_relative_displacement = max(
                    max_stable_relative_displacement,
                    float(
                        np.linalg.norm(
                            current_relative_position
                            - relative_tube_position_before_stable_hold
                        )
                    ),
                )
                max_stable_relative_rotation = max(
                    max_stable_relative_rotation,
                    _rotation_error(
                        data.xmat[tube_body_id].reshape(3, 3),
                        tube_rotations_before_stable_hold[target_tube_index],
                    ),
                )
        if label in ("transport_raise", "transport_horizontal", "transport_hold"):
            for finger_name in min_transport_force:
                min_transport_force[finger_name] = min(
                    min_transport_force[finger_name],
                    step_finger_force[finger_name],
                )
                transport_stage_min_force[label][finger_name] = min(
                    transport_stage_min_force[label][finger_name],
                    step_finger_force[finger_name],
                )
            tcp_rotation = data.site_xmat[site_id].reshape(3, 3)
            tube_rotation = data.xmat[tube_body_id].reshape(3, 3)
            current_relative_position = tcp_rotation.T @ (
                data.xpos[tube_body_id] - data.site_xpos[site_id]
            )
            max_transport_relative_displacement = max(
                max_transport_relative_displacement,
                float(
                    np.linalg.norm(
                        current_relative_position
                        - relative_tube_position_before_transport
                    )
                ),
            )
            max_transport_relative_rotation = max(
                max_transport_relative_rotation,
                _rotation_error(
                    tcp_rotation.T @ tube_rotation,
                    relative_tube_rotation_before_transport,
                ),
            )
            max_transport_world_rotation = max(
                max_transport_world_rotation,
                _rotation_error(tube_rotation, tube_rotation_before_transport),
            )
            suspended_hold_rack_contacts.extend(tube_rack_contacts())
        if label in ("placement_lower", "placement_support_settle"):
            tcp_rotation = data.site_xmat[site_id].reshape(3, 3)
            tube_rotation = data.xmat[tube_body_id].reshape(3, 3)
            current_relative_position = tcp_rotation.T @ (
                data.xpos[tube_body_id] - data.site_xpos[site_id]
            )
            placement_max_relative_displacement = max(
                placement_max_relative_displacement,
                float(
                    np.linalg.norm(
                        current_relative_position
                        - placement_relative_position_before_lower
                    )
                ),
            )
            placement_max_relative_rotation = max(
                placement_max_relative_rotation,
                _rotation_error(
                    tcp_rotation.T @ tube_rotation,
                    placement_relative_rotation_before_lower,
                ),
            )
        elif label in ("lift_followthrough", "pickup_settle"):
            current_relative_position = (
                data.xpos[tube_body_id] - data.site_xpos[site_id]
            )
            max_followthrough_relative_displacement = max(
                max_followthrough_relative_displacement,
                float(
                    np.linalg.norm(
                        current_relative_position
                        - relative_tube_position_before_followthrough
                    )
                ),
            )
            max_followthrough_relative_rotation = max(
                max_followthrough_relative_rotation,
                _rotation_error(
                    data.xmat[tube_body_id].reshape(3, 3),
                    tube_rotations_before_followthrough[target_tube_index],
                ),
            )
        return step_finger_force

    def move_tcp_to_position(
        target_position: np.ndarray,
        label: str,
        duration_s: float | None = None,
    ) -> None:
        nonlocal active_reference, active_pose, active_desired_position
        start_position = active_desired_position.copy()
        displacement = np.asarray(target_position, dtype=float) - start_position
        distance = float(np.linalg.norm(displacement))
        if duration_s is None:
            sample_count = max(1, int(math.ceil(distance / resolution)))
            steps_per_sample = (
                int(grasp_cfg["control_updates_per_waypoint"])
                * ik.simulation_substeps
            )
        else:
            if duration_s <= 0.0:
                raise ValueError("TCP waypoint duration must be positive")
            sample_count = max(1, int(math.ceil(duration_s / ik.dt)))
            steps_per_sample = ik.simulation_substeps
        for sample_index in range(1, sample_count + 1):
            fraction = sample_index / sample_count
            if duration_s is not None:
                fraction = minimum_jerk_fraction(fraction)
            active_desired_position = (
                start_position + displacement * fraction
            )
            target_command = active_desired_position + position_compensation
            active_pose = world_pose(target_command, command_quaternion)
            active_reference = _solve_reference(
                model,
                reference_data,
                ik,
                target_command,
                command_quaternion,
            )
            for _ in range(steps_per_sample):
                advance(label)

    def move_tcp_to_lift_offset(offset: float, label: str) -> None:
        target_position = grasp_position.copy()
        target_position[2] += offset
        move_tcp_to_position(target_position, label)

    for desired_position, waypoint_reference, waypoint_pose in approach_references:
        active_reference = waypoint_reference
        active_pose = waypoint_pose
        active_desired_position = desired_position
        for _ in range(int(grasp_cfg["control_updates_per_waypoint"])):
            for _ in range(ik.simulation_substeps):
                advance("approach")

    active_reference = approach_references[-1][1]
    active_pose = world_pose(command_position, command_quaternion)
    active_desired_position = grasp_position
    for _ in range(int(grasp_cfg["settle_updates"])):
        for _ in range(ik.simulation_substeps):
            advance("preclose")

    preclosure_tcp_position_error = float(
        np.linalg.norm(data.site_xpos[site_id] - grasp_position)
    )
    preclosure_tcp_orientation_error = _rotation_error(
        data.site_xmat[site_id].reshape(3, 3), target_rotation
    )
    preclosure_measurement_time = float(data.time)
    tube_positions_before_close = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    tube_rotations_before_close = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    opening = float(actuation["max_opening"])
    closed_opening = float(actuation["design_grasp_opening"])
    closing_steps = max(
        1,
        math.ceil(
            (opening - closed_opening) / (2.0 * velocity_limit * timestep)
        ),
    )
    for step_index in range(1, closing_steps + 1):
        target_width = opening - (
            (opening - closed_opening) * step_index / closing_steps
        )
        set_gripper_position(model, data, configs, target_width)
        advance("close")
    set_gripper_position(model, data, configs, closed_opening)

    settle_steps = math.ceil(float(monitoring["settle_duration"]) / timestep)
    for _ in range(settle_steps):
        advance("settle")

    tube_positions_before_hold = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    tube_rotations_before_hold = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    hold_steps = math.ceil(float(monitoring["stability_duration"]) / timestep)
    for _ in range(hold_steps):
        advance("hold")

    postclosure_hold_tcp_position_error = float(
        np.linalg.norm(data.site_xpos[site_id] - grasp_position)
    )
    postclosure_hold_tcp_orientation_error = _rotation_error(
        data.site_xmat[site_id].reshape(3, 3), target_rotation
    )
    postclosure_hold_measurement_time = float(data.time)
    assert is_grasp_stable(
        model,
        data,
        tube_body_id,
        min_contacts=int(monitoring["min_contacts"]),
        min_force=min_contact_force,
    )
    tube_positions_before_lift = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    tube_rotations_before_lift = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    tcp_position_before_lift = data.site_xpos[site_id].copy()
    grasp_tube_translation = np.linalg.norm(
        tube_positions_before_lift - initial_tube_positions, axis=1
    )
    grasp_tube_rotation = np.asarray(
        [
            _rotation_error(tube_rotations_before_lift[index], rotation)
            for index, rotation in enumerate(initial_tube_rotations)
        ]
    )

    move_tcp_to_lift_offset(float(pickup_offsets[0]), "lift_initial")
    initial_lift_settle_steps = math.ceil(
        float(monitoring["settle_duration"]) / timestep
    )
    for _ in range(initial_lift_settle_steps):
        advance("lift_settle")

    tube_positions_before_followthrough = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    tube_rotations_before_followthrough = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    relative_tube_position_before_followthrough = (
        data.xpos[tube_body_id] - data.site_xpos[site_id]
    )
    assert is_grasp_stable(
        model,
        data,
        tube_body_id,
        min_contacts=int(monitoring["min_contacts"]),
        min_force=min_contact_force,
    )
    tcp_position_after_initial_lift = data.site_xpos[site_id].copy()
    tube_position_after_initial_lift = data.xpos[tube_body_id].copy()

    move_tcp_to_lift_offset(float(pickup_offsets[1]), "lift_followthrough")
    pickup_settle_steps = math.ceil(
        float(monitoring["settle_duration"]) / timestep
    )
    for _ in range(pickup_settle_steps):
        advance("pickup_settle")
    tcp_position_after_followthrough = data.site_xpos[site_id].copy()
    tube_position_after_followthrough = data.xpos[tube_body_id].copy()
    assert is_grasp_stable(
        model,
        data,
        tube_body_id,
        min_contacts=int(monitoring["min_contacts"]),
        min_force=min_contact_force,
    )
    tube_positions_before_suspended_hold = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    tube_rotations_before_suspended_hold = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    relative_tube_position_before_suspended_hold = (
        data.xpos[tube_body_id] - data.site_xpos[site_id]
    )
    relative_tube_position_before_suspended_seating = (
        relative_tube_position_before_suspended_hold.copy()
    )
    suspended_hold_steps = math.ceil(
        float(motion_cfg["hold_duration"]) / timestep
    )
    suspended_seating_steps = suspended_hold_steps // 2
    suspended_stable_steps = suspended_hold_steps - suspended_seating_steps
    for _ in range(suspended_seating_steps):
        advance("suspended_seating")
    tube_positions_before_stable_hold = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    tube_rotations_before_stable_hold = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    relative_tube_position_before_stable_hold = (
        data.xpos[tube_body_id] - data.site_xpos[site_id]
    )
    for _ in range(suspended_stable_steps):
        advance("suspended_stable")

    tube_position_after_pickup_hold = data.xpos[tube_body_id].copy()
    rack_contacts_at_hold = tube_rack_contacts()
    rack_geometry = configs["rack"]["geometry"]
    rack_height = float(
        rack_geometry["guide_depth"] + rack_geometry["floor_thickness"]
    )
    rack_top_z = max(
        float(position[2]) + rack_height
        for position in scene.rack_layout.positions.values()
    )
    output_rack = next(
        (
            rack
            for rack in configs["rack"]["racks"]["outputs"]
            if rack["category"] == tube.category
        ),
        None,
    )
    assert output_rack is not None, f"no output rack for category {tube.category}"
    output_rack_name = str(output_rack["name"])
    output_rack_position = np.asarray(
        scene.rack_layout.positions[output_rack_name], dtype=float
    )
    output_hole = np.asarray(
        scene.rack_layout.holes[output_rack_name][0], dtype=float
    )
    transport_tube_position = output_rack_position + output_hole
    transport_tube_position[2] = (
        rack_top_z + float(grasp_cfg["transport_clearance_above_rack_top"])
    )
    tcp_from_tube = data.site_xpos[site_id] - data.xpos[tube_body_id]
    transport_tcp_position = transport_tube_position + tcp_from_tube
    raise_tcp_position = active_desired_position.copy()
    raise_tcp_position[2] = transport_tcp_position[2]
    transport_tcp_rotation = data.site_xmat[site_id].reshape(3, 3).copy()
    tube_rotation_before_transport = data.xmat[tube_body_id].reshape(3, 3).copy()
    relative_tube_position_before_transport = transport_tcp_rotation.T @ (
        data.xpos[tube_body_id] - data.site_xpos[site_id]
    )
    relative_tube_rotation_before_transport = (
        transport_tcp_rotation.T @ tube_rotation_before_transport
    )
    transport_speed = float(grasp_cfg["transport_tcp_nominal_speed"])
    assert transport_speed > 0.0
    raise_duration = max(
        ik.dt,
        float(np.linalg.norm(raise_tcp_position - active_desired_position))
        / transport_speed,
    )
    move_tcp_to_position(
        raise_tcp_position, "transport_raise", duration_s=raise_duration
    )
    horizontal_duration = max(
        ik.dt,
        float(np.linalg.norm(transport_tcp_position - active_desired_position))
        / transport_speed,
    )
    move_tcp_to_position(
        transport_tcp_position,
        "transport_horizontal",
        duration_s=horizontal_duration,
    )
    transport_hold_steps = math.ceil(
        float(motion_cfg["hold_duration"]) / timestep
    )
    for _ in range(transport_hold_steps):
        advance("transport_hold")

    rack_contacts_after_transport = tube_rack_contacts()
    transport_tube_position_error = float(
        np.linalg.norm(data.xpos[tube_body_id] - transport_tube_position)
    )
    transport_tcp_final_position_error = float(
        np.linalg.norm(data.site_xpos[site_id] - transport_tcp_position)
    )
    transport_tcp_final_orientation_error = _rotation_error(
        data.site_xmat[site_id].reshape(3, 3), target_rotation
    )
    transport_grasp_stable = is_grasp_stable(
        model,
        data,
        tube_body_id,
        min_contacts=int(monitoring["min_contacts"]),
        min_force=min_contact_force,
    )

    output_rack_body_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, output_rack_name
    )
    placement_rack_body_id = output_rack_body_id
    slot_center_xy = output_rack_position[:2] + output_hole[:2]
    support_candidates = [
        geom_id
        for geom_id in range(model.ngeom)
        if int(model.geom_bodyid[geom_id]) == output_rack_body_id
        and _geom_name(model, geom_id).startswith(
            f"{output_rack_name}_support_pad_"
        )
    ]
    assert support_candidates, f"no support pads found in {output_rack_name}"
    placement_support_geom_id = min(
        support_candidates,
        key=lambda geom_id: float(
            np.linalg.norm(data.geom_xpos[geom_id][:2] - slot_center_xy)
        ),
    )
    support_surface_z = float(
        data.geom_xpos[placement_support_geom_id][2]
        + model.geom_size[placement_support_geom_id][2]
    )
    slot_wall_top_z = float(
        output_rack_position[2]
        + rack_geometry["guide_depth"]
        + rack_geometry["floor_thickness"]
    )
    slot_wall_bottom_z = slot_wall_top_z - float(rack_geometry["wall_height"])
    tube_radius = float(configs["tube"]["dimensions"]["body_diameter"]) / 2.0
    tube_body_length = float(configs["tube"]["dimensions"]["body_length"])
    opening_width = float(rack_geometry["aperture_width"])

    alignment_tolerance = float(
        configs["rack"]["insertion_tolerance"]["lateral_error"]
    )
    for _ in range(3):
        tube_origin = data.xpos[tube_body_id].copy()
        tube_rotation = data.xmat[tube_body_id].reshape(3, 3).copy()
        tube_axis = tube_rotation[:, 2]
        lower_origin_z = support_surface_z + tube_radius * float(
            np.linalg.norm(tube_axis[:2])
        )
        projected_origin = tube_origin.copy()
        projected_origin[2] = lower_origin_z
        centerline_positions = [
            projected_origin[:2]
            + tube_axis[:2]
            * ((height - projected_origin[2]) / tube_axis[2])
            for height in (slot_wall_bottom_z, slot_wall_top_z)
        ]
        centerline_midpoint = np.mean(centerline_positions, axis=0)
        correction = slot_center_xy - centerline_midpoint
        if float(np.linalg.norm(correction)) <= alignment_tolerance:
            break
        placement_alignment_correction += correction
        placement_alignment_moves.append(
            (float(correction[0]), float(correction[1]))
        )
        alignment_tcp_target = active_desired_position.copy()
        alignment_tcp_target[:2] += correction
        alignment_duration = max(
            ik.dt,
            float(np.linalg.norm(correction)) / transport_speed,
        )
        move_tcp_to_position(
            alignment_tcp_target,
            "placement_align",
            duration_s=alignment_duration,
        )
        alignment_settle_steps = math.ceil(
            float(monitoring["settle_duration"]) / timestep
        )
        for _ in range(alignment_settle_steps):
            advance("placement_align_settle")
        assert is_grasp_stable(
            model,
            data,
            tube_body_id,
            min_contacts=int(monitoring["min_contacts"]),
            min_force=min_contact_force,
        ), "grasp was lost while aligning above the output slot"
    else:
        raise AssertionError(
            "tube alignment did not converge within three live corrections: "
            f"moves={placement_alignment_moves}, "
            f"tube_origin={data.xpos[tube_body_id].tolist()}, "
            f"tube_axis={data.xmat[tube_body_id].reshape(3, 3)[:, 2].tolist()}"
        )

    tube_origin = data.xpos[tube_body_id].copy()
    tube_rotation = data.xmat[tube_body_id].reshape(3, 3).copy()
    tube_axis = tube_rotation[:, 2]
    lower_origin_z = support_surface_z + tube_radius * float(
        np.linalg.norm(tube_axis[:2])
    )
    projected_origin = tube_origin.copy()
    projected_origin[2] = lower_origin_z
    placement_clearances_before_lower = _tube_slot_wall_clearances(
        projected_origin,
        tube_rotation,
        slot_center_xy,
        slot_wall_bottom_z,
        slot_wall_top_z,
        opening_width,
        tube_radius,
    )
    assert min(placement_clearances_before_lower.values()) > 0.0, (
        "tube envelope does not clear all four output-slot walls: "
        f"{placement_clearances_before_lower}; "
        f"alignment_moves={placement_alignment_moves}; "
        f"tube_origin={tube_origin.tolist()}; axis={tube_axis.tolist()}"
    )
    assert tube_origin[2] > slot_wall_top_z, (
        "tube must remain above the output slot before lowering"
    )

    placement_tcp_rotation = data.site_xmat[site_id].reshape(3, 3)
    placement_relative_position_before_lower = placement_tcp_rotation.T @ (
        data.xpos[tube_body_id] - data.site_xpos[site_id]
    )
    placement_relative_rotation_before_lower = (
        placement_tcp_rotation.T @ tube_rotation
    )
    desired_tube_origin = tube_origin.copy()
    desired_tube_origin[2] = lower_origin_z
    lower_tcp_target = active_desired_position + (
        desired_tube_origin - tube_origin
    )
    lower_duration = max(
        ik.dt,
        float(np.linalg.norm(lower_tcp_target - active_desired_position))
        / transport_speed,
    )
    move_tcp_to_position(
        lower_tcp_target,
        "placement_lower",
        duration_s=lower_duration,
    )
    placement_settle_steps = math.ceil(
        float(motion_cfg["hold_duration"]) / timestep
    )
    for _ in range(placement_settle_steps):
        advance("placement_support_settle")
    assert placement_support_contacts, (
        f"{tube.body_name} did not contact the intended support pad "
        f"{_geom_name(model, placement_support_geom_id)}"
    )
    placement_grasp_stable_at_support = is_grasp_stable(
        model,
        data,
        tube_body_id,
        min_contacts=int(monitoring["min_contacts"]),
        min_force=min_contact_force,
    )
    placement_tube_origin_before_release = data.xpos[tube_body_id].copy()

    opening_steps = max(
        1,
        math.ceil(
            (float(actuation["max_opening"]) - closed_opening)
            / (2.0 * velocity_limit * timestep)
        ),
    )
    for step_index in range(1, opening_steps + 1):
        target_width = closed_opening + (
            (float(actuation["max_opening"]) - closed_opening)
            * step_index
            / opening_steps
        )
        set_gripper_position(model, data, configs, target_width)
        advance("placement_open")

    release_settle_steps = math.ceil(
        float(motion_cfg["hold_duration"]) / timestep
    )
    for _ in range(release_settle_steps):
        advance("placement_release_settle")
    placement_tube_origin_after_settle = data.xpos[tube_body_id].copy()
    placement_post_release_motion = float(
        np.linalg.norm(
            placement_tube_origin_after_settle
            - placement_tube_origin_before_release
        )
    )
    placement_remaining_gripper_contacts = get_gripper_contacts(
        model, data, tuple(tube_geom_set)
    )
    final_finger_positions = np.asarray(
        [data.qpos[model.jnt_qposadr[joint_id]] for joint_id in finger_joint_ids]
    )
    finger_joint_lower = float(model.jnt_range[finger_joint_ids[0], 0])
    placement_measured_opening = closed_opening + float(
        np.sum(final_finger_positions - finger_joint_lower)
    )
    placement_opening_sufficient = bool(
        placement_measured_opening
        > float(configs["tube"]["dimensions"]["cap_diameter"])
        and not placement_remaining_gripper_contacts
    )
    placement_free_joint_preserved = (
        model.jnt_type[
            mujoco.mj_name2id(
                model,
                mujoco.mjtObj.mjOBJ_JOINT,
                f"{tube.body_name}_free",
            )
        ]
        == mujoco.mjtJoint.mjJNT_FREE
    )

    placement_tcp_position_before_retract = data.site_xpos[site_id].copy()
    placement_tube_origin_before_retract = data.xpos[tube_body_id].copy()
    retract_tcp_target = active_desired_position.copy()
    retract_tcp_target[2] += float(
        grasp_cfg["transport_clearance_above_rack_top"]
    )
    retract_duration = max(
        ik.dt,
        float(np.linalg.norm(retract_tcp_target - active_desired_position))
        / transport_speed,
    )
    move_tcp_to_position(
        retract_tcp_target,
        "placement_retract",
        duration_s=retract_duration,
    )
    placement_tcp_position_after_retract = data.site_xpos[site_id].copy()
    placement_tube_origin_after_retract = data.xpos[tube_body_id].copy()
    placement_retract_tube_motion = float(
        np.linalg.norm(
            placement_tube_origin_after_retract
            - placement_tube_origin_before_retract
        )
    )
    placement_remaining_gripper_contacts = get_gripper_contacts(
        model, data, tuple(tube_geom_set)
    )
    placement_clearances_after_release = _tube_slot_wall_clearances(
        data.xpos[tube_body_id].copy(),
        data.xmat[tube_body_id].reshape(3, 3).copy(),
        slot_center_xy,
        slot_wall_bottom_z,
        slot_wall_top_z,
        opening_width,
        tube_radius,
    )
    placement_support_contact_force_at_end = 0.0
    for contact_index in range(data.ncon):
        contact = data.contact[contact_index]
        geom1, geom2 = int(contact.geom1), int(contact.geom2)
        if (geom1 == tube_body_geom_id and geom2 == placement_support_geom_id) or (
            geom2 == tube_body_geom_id and geom1 == placement_support_geom_id
        ):
            wrench = np.zeros(6)
            mujoco.mj_contactForce(model, data, contact_index, wrench)
            placement_support_contact_force_at_end += abs(float(wrench[0]))
    placement_support_contact_at_end = placement_support_contact_force_at_end > 0.0
    placement_final_tube_position = data.xpos[tube_body_id].copy()
    placement_final_tube_rotation = (
        data.xmat[tube_body_id].reshape(3, 3).copy()
    )
    placement_final_tube_center = placement_final_tube_position + (
        placement_final_tube_rotation
        @ np.array([0.0, 0.0, tube_body_length / 2.0])
    )
    placement_final_tube_axis_tilt = math.acos(
        float(np.clip(placement_final_tube_rotation[2, 2], -1.0, 1.0))
    )
    placement_succeeded = (
        placement_support_contact_at_end
        and min(placement_clearances_after_release.values()) >= 0.0
        and placement_opening_sufficient
        and not placement_remaining_gripper_contacts
        and placement_free_joint_preserved
        and not placement_unexpected_contacts
    )

    final_contacts = get_gripper_contacts(model, data, tuple(tube_geom_set))
    final_tube_translation = np.linalg.norm(
        np.asarray([data.xpos[body_id] for body_id in tube_body_ids])
        - initial_tube_positions,
        axis=1,
    )
    final_tube_rotation = np.asarray(
        [
            _rotation_error(
                data.xmat[body_id].reshape(3, 3),
                initial_tube_rotations[index],
            )
            for index, body_id in enumerate(tube_body_ids)
        ]
    )
    initial_lift_tcp_rise = float(
        tcp_position_after_initial_lift[2] - tcp_position_before_lift[2]
    )
    initial_lift_tube_rise = float(
        tube_position_after_initial_lift[2]
        - tube_positions_before_lift[target_tube_index][2]
    )
    followthrough_tcp_rise = float(
        tcp_position_after_followthrough[2] - tcp_position_after_initial_lift[2]
    )
    followthrough_tube_rise = float(
        tube_position_after_followthrough[2] - tube_position_after_initial_lift[2]
    )
    total_tube_rise = float(
        tube_position_after_pickup_hold[2]
        - initial_tube_positions[target_tube_index][2]
    )
    rack_clear = (
        not suspended_hold_rack_contacts
        and not rack_contacts_at_hold
        and not rack_contacts_after_transport
    )
    stable = transport_grasp_stable
    finger_range = np.asarray(
        [model.jnt_range[joint_id] for joint_id in finger_joint_ids]
    )
    actuator_range = model.actuator_forcerange[actuator_id]
    record_property("initial_lift_tcp_rise_m", initial_lift_tcp_rise)
    record_property("initial_lift_tube_rise_m", initial_lift_tube_rise)
    record_property("followthrough_tcp_rise_m", followthrough_tcp_rise)
    record_property("followthrough_tube_rise_m", followthrough_tube_rise)
    record_property("total_tube_rise_m", total_tube_rise)
    record_property(
        "post_seating_relative_slip_m", max_followthrough_relative_displacement
    )
    record_property(
        "preclosure_tcp_position_error_m", preclosure_tcp_position_error
    )
    record_property(
        "preclosure_tcp_orientation_error_rad", preclosure_tcp_orientation_error
    )
    record_property(
        "preclosure_measurement_time_s", preclosure_measurement_time
    )
    record_property(
        "postclosure_hold_tcp_position_error_m",
        postclosure_hold_tcp_position_error,
    )
    record_property(
        "postclosure_hold_tcp_orientation_error_rad",
        postclosure_hold_tcp_orientation_error,
    )
    record_property(
        "postclosure_hold_measurement_time_s",
        postclosure_hold_measurement_time,
    )
    record_property(
        "suspended_hold_relative_slip_m", max_suspended_relative_displacement
    )
    record_property(
        "suspended_seating_relative_slip_m",
        max_suspended_seating_relative_displacement,
    )
    record_property(
        "stable_hold_relative_slip_m", max_stable_relative_displacement
    )
    record_property(
        "suspended_hold_left_min_force_N",
        min_suspended_hold_force["left_finger"],
    )
    record_property(
        "suspended_hold_right_min_force_N",
        min_suspended_hold_force["right_finger"],
    )
    record_property(
        "transport_left_min_force_N",
        min_transport_force["left_finger"],
    )
    record_property(
        "transport_right_min_force_N",
        min_transport_force["right_finger"],
    )
    record_property(
        "transport_stage_min_force_N", str(transport_stage_min_force)
    )
    record_property("transport_destination_rack", output_rack_name)
    record_property(
        "transport_tube_position_error_m", transport_tube_position_error
    )
    record_property(
        "transport_tcp_position_error_m", transport_tcp_final_position_error
    )
    record_property(
        "transport_endpoint_measurement_time_s", float(data.time)
    )
    record_property(
        "transport_relative_slip_m", max_transport_relative_displacement
    )
    record_property(
        "transport_relative_rotation_rad", max_transport_relative_rotation
    )
    record_property(
        "transport_world_tube_rotation_rad", max_transport_world_rotation
    )
    record_property(
        "placement_alignment_correction_m",
        placement_alignment_correction.tolist(),
    )
    record_property(
        "placement_alignment_moves_m", str(placement_alignment_moves)
    )
    record_property(
        "placement_predicted_clearances_before_lower_m",
        str(placement_clearances_before_lower),
    )
    record_property(
        "placement_relative_translation_during_descent_m",
        placement_max_relative_displacement,
    )
    record_property(
        "placement_relative_rotation_during_descent_rad",
        placement_max_relative_rotation,
    )
    record_property(
        "placement_support_contact_events", len(placement_support_contacts)
    )
    record_property(
        "placement_support_force_at_end_N",
        placement_support_contact_force_at_end,
    )
    record_property(
        "placement_grasp_monitor_at_support",
        placement_grasp_stable_at_support,
    )
    record_property(
        "placement_post_release_motion_m", placement_post_release_motion
    )
    record_property(
        "placement_tube_motion_during_retract_m",
        placement_retract_tube_motion,
    )
    record_property(
        "placement_tcp_retract_distance_m",
        float(
            np.linalg.norm(
                placement_tcp_position_after_retract
                - placement_tcp_position_before_retract
            )
        ),
    )
    record_property(
        "placement_final_tube_origin_m",
        placement_final_tube_position.tolist(),
    )
    record_property(
        "placement_final_tube_center_m",
        placement_final_tube_center.tolist(),
    )
    record_property(
        "placement_final_tube_orientation_matrix",
        placement_final_tube_rotation.tolist(),
    )
    record_property(
        "placement_final_axis_tilt_rad", placement_final_tube_axis_tilt
    )
    record_property(
        "placement_final_wall_clearances_m",
        str(placement_clearances_after_release),
    )
    record_property(
        "placement_gripper_opening_m",
        placement_measured_opening,
    )
    record_property(
        "placement_gripper_opening_sufficient",
        placement_opening_sufficient,
    )
    record_property(
        "placement_remaining_gripper_contacts",
        len(placement_remaining_gripper_contacts),
    )
    record_property(
        "placement_independent_free_joint",
        placement_free_joint_preserved,
    )
    record_property(
        "placement_unexpected_contacts",
        str(placement_unexpected_contacts[:5]),
    )
    record_property("placement_succeeded", placement_succeeded)
    record_property("suspended_hold_duration_s", suspended_hold_steps * timestep)
    record_property("transport_hold_duration_s", transport_hold_steps * timestep)
    record_property("stable_hold_duration_s", suspended_stable_steps * timestep)
    record_property("clear_of_input_rack", rack_clear)
    cap_contact_stage_metrics = {}
    for label in sorted({event[0] for event in cap_contact_events}):
        stage_contacts = [
            event for event in cap_contact_events if event[0] == label
        ]
        cap_contact_stage_metrics[label] = {
            "count": len(stage_contacts),
            "first_time_s": min(event[1] for event in stage_contacts),
            "last_time_s": max(event[1] for event in stage_contacts),
            "max_penetration_m": max(max(0.0, -event[4]) for event in stage_contacts),
            "max_contact_force_N": max(event[5] for event in stage_contacts),
            "geom_pairs": sorted(
                {f"{event[2]} / {event[3]}" for event in stage_contacts}
            ),
        }
    record_property("cap_contact_stages", str(cap_contact_stage_metrics))
    record_property("unexpected_robot_contacts", str(unexpected_contacts[:3]))
    record_property("tube_neighbour_contacts", str(tube_neighbour_contacts[:3]))
    diagnostics = (
        f"stable={stable}, final_contacts={final_contacts}, "
        f"V_faces={sorted(seen_v_faces)}, min_hold_force={min_hold_force}, "
        f"unexpected_contacts={unexpected_contacts[:3]}, "
        f"cap_contact_stages={cap_contact_stage_metrics}, "
        f"tube_neighbour_contacts={tube_neighbour_contacts[:3]}, "
        f"robot_candidates={robot_candidate_count}, "
        f"min_robot_candidate_distance={min_robot_candidate_distance:.9g} m, "
        f"max_contact_force={max_contact_force:.9g} N, "
        f"max_actuator_force={max_actuator_force:.9g} N "
        f"(compiled range {actuator_range}), "
        f"max_finger_velocity={max_finger_velocity:.9g} m/s, "
        f"max_tcp_error=({max_tcp_position_error:.9g} m, "
        f"{max_tcp_orientation_error:.9g} rad), "
        f"preclosure_tcp_error=({preclosure_tcp_position_error:.9g} m, "
        f"{preclosure_tcp_orientation_error:.9g} rad) at "
        f"{preclosure_measurement_time:.6g} s, "
        f"postclosure_hold_tcp_error="
        f"({postclosure_hold_tcp_position_error:.9g} m, "
        f"{postclosure_hold_tcp_orientation_error:.9g} rad) at "
        f"{postclosure_hold_measurement_time:.6g} s, "
        f"transport_tcp_endpoint_error="
        f"({transport_tcp_final_position_error:.9g} m, "
        f"{transport_tcp_final_orientation_error:.9g} rad), "
        f"tube_max_translation={float(np.max(max_tube_translation)):.9g} m, "
        f"tube_max_rotation={float(np.max(max_tube_rotation)):.9g} rad, "
        f"approach_max_translation={float(np.max(max_approach_translation)):.9g} m, "
        f"approach_max_rotation={float(np.max(max_approach_rotation)):.9g} rad, "
        f"closure_seating_translation={float(np.max(max_closure_translation)):.9g} m, "
        f"closure_seating_rotation={float(np.max(max_closure_rotation)):.9g} rad, "
        f"hold_max_translation={float(np.max(max_hold_translation)):.9g} m, "
        f"hold_max_rotation={float(np.max(max_hold_rotation)):.9g} rad, "
        f"initial_lift_peak_translation="
        f"{float(np.max(max_initial_lift_translation)):.9g} m, "
        f"initial_lift_peak_rotation="
        f"{float(np.max(max_initial_lift_rotation)):.9g} rad, "
        f"initial_lift_tcp_rise={initial_lift_tcp_rise:.9g} m, "
        f"initial_lift_tube_rise={initial_lift_tube_rise:.9g} m, "
        f"followthrough_tcp_rise={followthrough_tcp_rise:.9g} m, "
        f"followthrough_tube_rise={followthrough_tube_rise:.9g} m, "
        f"total_tube_rise={total_tube_rise:.9g} m, "
        f"transport_destination_rack={output_rack_name}, "
        f"transport_tube_position_error={transport_tube_position_error:.9g} m, "
        f"transport_relative_slip={max_transport_relative_displacement:.9g} m, "
        f"transport_relative_rotation={max_transport_relative_rotation:.9g} rad, "
        f"transport_world_rotation={max_transport_world_rotation:.9g} rad, "
        f"transport_min_force={min_transport_force}, "
        f"transport_stage_min_force={transport_stage_min_force}, "
        f"placement_alignment={placement_alignment_correction.tolist()} m, "
        f"placement_alignment_moves={placement_alignment_moves}, "
        f"placement_clearances_before={placement_clearances_before_lower}, "
        f"placement_descent_relative_motion="
        f"({placement_max_relative_displacement:.9g} m, "
        f"{placement_max_relative_rotation:.9g} rad), "
        f"placement_support_contacts={len(placement_support_contacts)}, "
        f"placement_support_force_end={placement_support_contact_force_at_end:.9g} N, "
        f"placement_grasp_monitor_at_support={placement_grasp_stable_at_support}, "
        f"placement_release_motion={placement_post_release_motion:.9g} m, "
        f"placement_retract_tube_motion={placement_retract_tube_motion:.9g} m, "
        f"placement_final_origin={placement_final_tube_position.tolist()} m, "
        f"placement_final_center={placement_final_tube_center.tolist()} m, "
        f"placement_final_axis_tilt={placement_final_tube_axis_tilt:.9g} rad, "
        f"placement_final_clearances={placement_clearances_after_release}, "
        f"placement_support_contact={placement_support_contact_at_end}, "
        f"placement_measured_opening={placement_measured_opening:.9g} m, "
        f"placement_opening_sufficient={placement_opening_sufficient}, "
        f"placement_remaining_gripper_contacts="
        f"{len(placement_remaining_gripper_contacts)}, "
        f"placement_free_joint={placement_free_joint_preserved}, "
        f"placement_unexpected_contacts={placement_unexpected_contacts[:5]}, "
        f"placement_succeeded={placement_succeeded}, "
        f"followthrough_relative_slip={max_followthrough_relative_displacement:.9g} m, "
        f"followthrough_relative_rotation={max_followthrough_relative_rotation:.9g} rad, "
        f"suspended_hold_relative_slip={max_suspended_relative_displacement:.9g} m, "
        f"suspended_seating_relative_slip="
        f"{max_suspended_seating_relative_displacement:.9g} m, "
        f"suspended_hold_relative_rotation={max_suspended_relative_rotation:.9g} rad, "
        f"stable_hold_relative_slip={max_stable_relative_displacement:.9g} m, "
        f"stable_hold_relative_rotation={max_stable_relative_rotation:.9g} rad, "
        f"suspended_hold_min_force={min_suspended_hold_force}, "
        f"rack_contacts_at_hold={rack_contacts_at_hold}, "
        f"suspended_hold_rack_contacts={suspended_hold_rack_contacts[:3]}, "
        f"rack_contacts_after_transport={rack_contacts_after_transport}, "
        f"final_tube_translation={final_tube_translation.tolist()}, "
        f"final_tube_rotation={final_tube_rotation.tolist()}, "
        f"grasp_tube_translation={grasp_tube_translation.tolist()}, "
        f"grasp_tube_rotation={grasp_tube_rotation.tolist()}, "
        f"finger_position_change="
        f"{(final_finger_positions - initial_finger_positions).tolist()}, "
        f"finger_joint_ranges={finger_range.tolist()}, "
        f"finger_limits_respected={finger_limits_respected}, "
        f"steps={step_count}, simulation_time={data.time:.6g} s"
    )
    both_v_faces = all(
        any(
            face.startswith(f"{finger_name}_v_contact_")
            for face in seen_v_faces
        )
        for finger_name in ("left_finger", "right_finger")
    )
    stable_hold = all(
        min_hold_force[finger_name] >= min_contact_force
        for finger_name in min_hold_force
    )
    stable_followthrough = all(
        min_followthrough_force[finger_name] >= min_contact_force
        and min_suspended_hold_force[finger_name] >= min_contact_force
        for finger_name in min_followthrough_force
    )
    within_motion = (
        float(np.max(max_approach_translation))
        <= float(motion_cfg["tube_translation_tolerance"])
        and float(np.max(max_approach_rotation))
        <= float(motion_cfg["tube_orientation_tolerance"])
        and float(np.max(max_hold_translation))
        <= float(motion_cfg["tube_translation_tolerance"])
        and float(np.max(max_hold_rotation))
        <= float(motion_cfg["tube_orientation_tolerance"])
        and float(np.max(grasp_tube_translation))
        <= float(motion_cfg["tube_translation_tolerance"])
        and float(np.max(grasp_tube_rotation))
        <= float(motion_cfg["tube_orientation_tolerance"])
        and float(np.max(max_stable_hold_translation))
        <= float(motion_cfg["tube_translation_tolerance"])
        and float(np.max(max_stable_hold_rotation))
        <= float(motion_cfg["tube_orientation_tolerance"])
        and max_stable_relative_displacement
        <= float(motion_cfg["tube_translation_tolerance"])
        and max_stable_relative_rotation
        <= float(motion_cfg["tube_orientation_tolerance"])
        and max_transport_relative_displacement
        <= float(motion_cfg["tube_translation_tolerance"])
        and max_transport_relative_rotation
        <= float(motion_cfg["tube_orientation_tolerance"])
    )
    pickup_succeeded = (
        initial_lift_tcp_rise > 0.0
        and initial_lift_tube_rise > 0.0
        and followthrough_tcp_rise > 0.0
        and total_tube_rise > 0.0
        and rack_clear
    )
    within_speed = max_finger_velocity <= velocity_limit + 1e-6
    within_actuator_force = (
        max_actuator_force
        <= max(abs(float(value)) for value in actuator_range) + 1e-9
        and max_contact_force <= force_limit
    )
    stable_transport = all(
        min_transport_force[finger_name] >= min_contact_force
        for finger_name in min_transport_force
    )
    transport_endpoint_tolerance = float(
        grasp_cfg["final_position_tolerance"]
    ) + float(motion_cfg["tube_translation_tolerance"])
    transport_succeeded = (
        stable_transport
        and transport_tube_position_error <= transport_endpoint_tolerance
        and rack_clear
    )
    assert (
        both_v_faces
        and stable
        and stable_hold
        and stable_followthrough
        and stable_transport
        and not unexpected_contacts
        and not tube_neighbour_contacts
        and within_motion
        and pickup_succeeded
        and transport_succeeded
        and within_speed
        and within_actuator_force
        and finger_limits_respected
        and placement_succeeded
        and max_tcp_position_error <= float(motion_cfg["position_tolerance"])
        and preclosure_measurement_time < postclosure_hold_measurement_time
        and transport_tcp_final_position_error
        <= float(grasp_cfg["final_position_tolerance"])
        and transport_tcp_final_orientation_error
        <= float(grasp_cfg["final_orientation_tolerance"])
    ), diagnostics
