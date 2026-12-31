"""Compiled-geometry grasp pose and pre-closure approach regressions."""

from pathlib import Path

import mujoco
import numpy as np
import pytest

from tubesim.config import load_configs
from tubesim.model.scene_builder import SceneBundle, build_scene
from tubesim.planning.ik import DifferentialIK, world_pose
from tubesim.robot.robot_state import arm_actuator_ids, arm_joint_ids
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
    joint_ids = arm_joint_ids(model)
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, ik.site_name)
    for _ in range(1200):
        result = ik.step(data, target)
        for joint_id, joint_target in zip(
            joint_ids, result.arm_targets, strict=True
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


def _body_id(model: mujoco.MjModel, name: str) -> int:
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    assert body_id >= 0, f"missing body {name!r}"
    return body_id


def test_configured_grasp_pose_is_reachable_and_collision_free(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    ik = DifferentialIK(model, configs)
    tube = scene.tube_placements[0]
    grasp_height = float(configs["gripper"]["v_groove_geometry"][
        "grasp_center_from_body_bottom"
    ])
    target_position = np.asarray(tube.position) + np.array([0.0, 0.0, grasp_height])
    target_quaternion = np.asarray(configs["robot"]["grasp_approach"][
        "target_quaternion_wxyz"
    ])
    target = world_pose(target_position, target_quaternion)
    reference = _solve_reference(
        model, data, ik, target_position, target_quaternion
    )
    data.qpos[:] = reference
    mujoco.mj_forward(model, data)

    joint_ids = arm_joint_ids(model)
    joint_positions = np.asarray(
        [data.qpos[model.jnt_qposadr[joint_id]] for joint_id in joint_ids]
    )
    joint_ranges = np.asarray([model.jnt_range[joint_id] for joint_id in joint_ids])
    buffer = float(configs["robot"]["inverse_kinematics"]["joint_limit_buffer"])
    assert np.all(joint_positions >= joint_ranges[:, 0] + buffer)
    assert np.all(joint_positions <= joint_ranges[:, 1] - buffer)

    tcp_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, ik.site_name)
    tcp_rotation = data.site_xmat[tcp_id].reshape(3, 3)
    target_rotation = target.rotation().as_matrix()
    assert np.linalg.norm(data.site_xpos[tcp_id] - target_position) <= 1e-5
    assert _rotation_error(tcp_rotation, target_rotation) <= 1e-4
    assert target_rotation[:, 2] == pytest.approx([0.0, 0.0, 1.0], abs=1e-12)
    assert target_rotation[2, 1] == pytest.approx(0.0, abs=1e-12)
    assert target_rotation[:, 1] == pytest.approx(
        [-np.sin(np.pi / 4), np.cos(np.pi / 4), 0.0], abs=1e-12
    )

    root_id = _body_id(model, "link0")
    robot_contacts = [
        (_geom_name(model, int(data.contact[index].geom1)),
         _geom_name(model, int(data.contact[index].geom2)),
         float(data.contact[index].dist))
        for index in range(data.ncon)
        if _is_robot_geom(model, int(data.contact[index].geom1), root_id)
        or _is_robot_geom(model, int(data.contact[index].geom2), root_id)
    ]
    assert robot_contacts == []

    gripper = configs["gripper"]["actuation"]
    assert gripper["max_opening"] == pytest.approx(0.026)
    assert gripper["travel_total"] == pytest.approx(
        gripper["max_opening"] - gripper["design_grasp_opening"]
    )
    assert gripper["travel_per_finger"] == pytest.approx(
        gripper["travel_total"] / 2
    )


def test_dynamic_high_to_grasp_approach_has_no_forbidden_contact(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    robot_config = configs["robot"]
    approach_config = robot_config["grasp_approach"]
    motion_config = robot_config["motion_demo"]
    tube = scene.tube_placements[0]
    data = mujoco.MjData(model)
    reference_data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    reset_simulation(scene, reference_data, configs)
    ik = DifferentialIK(model, configs)

    grasp_height = float(configs["gripper"]["v_groove_geometry"][
        "grasp_center_from_body_bottom"
    ])
    grasp_position = np.asarray(tube.position) + np.array(
        [0.0, 0.0, grasp_height]
    )
    high_position = grasp_position + np.array(
        [0.0, 0.0, float(motion_config["approach_clearance"])]
    )
    target_quaternion = np.asarray(approach_config["target_quaternion_wxyz"])
    tracking = approach_config["tracking_compensation"]
    position_compensation = np.asarray(tracking["translation_world"], dtype=float)
    orientation_compensation = np.asarray(
        tracking["rotation_target_local_quaternion_wxyz"], dtype=float
    )
    command_quaternion = _multiply_quaternions_wxyz(
        target_quaternion, orientation_compensation
    )
    high_reference = _solve_reference(
        model, reference_data, ik, high_position, target_quaternion
    )

    resolution = float(approach_config["path_resolution"])
    sample_count = int(np.ceil(
        (high_position[2] - grasp_position[2]) / resolution
    ))
    desired_heights = np.linspace(
        high_position[2], grasp_position[2], sample_count + 1
    )[1:]
    references: list[tuple[float, np.ndarray]] = []
    for desired_height in desired_heights:
        desired_position = np.array(
            [grasp_position[0], grasp_position[1], desired_height]
        )
        command_position = desired_position + position_compensation
        reference = _solve_reference(
            model, reference_data, ik, command_position, command_quaternion
        )
        references.append((float(desired_height), reference))

    for index, (joint_id, actuator_id) in enumerate(
        zip(arm_joint_ids(model), arm_actuator_ids(model), strict=True)
    ):
        address = int(model.jnt_qposadr[joint_id])
        data.qpos[address] = high_reference[address]
        data.ctrl[actuator_id] = high_reference[address]
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, ik.site_name)
    mujoco.mj_forward(model, data)
    assert data.site_xpos[site_id] == pytest.approx(high_position, abs=1e-5)
    assert _rotation_error(
        data.site_xmat[site_id].reshape(3, 3),
        world_pose([0.0, 0.0, 0.0], target_quaternion).rotation().as_matrix(),
    ) <= 1e-4

    tube_body_ids = [_body_id(model, placement.body_name) for placement in scene.tube_placements]
    initial_tube_positions = np.asarray(
        [data.xpos[body_id].copy() for body_id in tube_body_ids]
    )
    initial_tube_rotations = np.asarray(
        [data.xmat[body_id].reshape(3, 3).copy() for body_id in tube_body_ids]
    )
    for placement in scene.tube_placements:
        free_joint = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f"{placement.body_name}_free"
        )
        assert free_joint >= 0
        assert model.jnt_type[free_joint] == mujoco.mjtJoint.mjJNT_FREE
    assert model.neq == 1
    assert model.eq_type[0] == mujoco.mjtEq.mjEQ_JOINT

    gripper_actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "actuator8"
    )
    initial_gripper_control = float(data.ctrl[gripper_actuator_id])
    root_id = _body_id(model, "link0")
    joint_ids = arm_joint_ids(model)
    joint_addresses = [int(model.jnt_qposadr[joint_id]) for joint_id in joint_ids]
    joint_dofs = [int(model.jnt_dofadr[joint_id]) for joint_id in joint_ids]
    joint_ranges = np.asarray([model.jnt_range[joint_id] for joint_id in joint_ids])
    velocity_limits = np.asarray(robot_config["control"]["max_velocities"], dtype=float)
    target_rotation = world_pose([0.0, 0.0, 0.0], target_quaternion).rotation().as_matrix()
    translation_tolerance = float(motion_config["tube_translation_tolerance"])
    orientation_tolerance = float(motion_config["tube_orientation_tolerance"])
    maximum_tube_translation = np.zeros(len(tube_body_ids))
    maximum_tube_rotation = np.zeros(len(tube_body_ids))
    maximum_joint_velocity = np.zeros(len(joint_ids))
    maximum_path_position_error = 0.0
    maximum_path_orientation_error = 0.0
    minimum_joint_margin = float("inf")
    minimum_target_tube_clearance = float("inf")
    maximum_target_tube_force = 0.0
    current_desired_position = high_position.copy()

    def check_step() -> None:
        nonlocal minimum_target_tube_clearance, maximum_target_tube_force
        nonlocal minimum_joint_margin, maximum_path_position_error
        nonlocal maximum_path_orientation_error
        for contact_index in range(data.ncon):
            contact = data.contact[contact_index]
            first, second = int(contact.geom1), int(contact.geom2)
            first_robot = _is_robot_geom(model, first, root_id)
            second_robot = _is_robot_geom(model, second, root_id)
            if not (first_robot or second_robot):
                continue
            pair = (_geom_name(model, first), _geom_name(model, second))
            is_target_tube = (
                pair[0].startswith(tube.body_name)
                or pair[1].startswith(tube.body_name)
            )
            if is_target_tube:
                minimum_target_tube_clearance = min(
                    minimum_target_tube_clearance, float(contact.dist)
                )
            assert contact.dist > -1e-6, (
                f"robot interpenetration at t={data.time:.4f}s: {pair}, "
                f"distance={contact.dist:.9g} m"
            )
            if contact.dist <= 0.0:
                pytest.fail(
                    f"robot contact at t={data.time:.4f}s: {pair}, "
                    f"distance={contact.dist:.9g} m"
                )
            if is_target_tube:
                force = np.zeros(6)
                mujoco.mj_contactForce(model, data, contact_index, force)
                target_force = float(np.linalg.norm(force[:3]))
                maximum_target_tube_force = max(maximum_target_tube_force, target_force)
                assert target_force <= 1e-6, (
                    f"target tube contact force at t={data.time:.4f}s: {pair}, "
                    f"distance={contact.dist:.9g} m, force={target_force:.9g} N, "
                    f"TCP={data.site_xpos[site_id]}"
                )

        positions = np.asarray([data.qpos[address] for address in joint_addresses])
        margins = np.minimum(
            positions - joint_ranges[:, 0], joint_ranges[:, 1] - positions
        )
        minimum_joint_margin = min(minimum_joint_margin, float(np.min(margins)))
        assert np.all(positions >= joint_ranges[:, 0] - 1e-8)
        assert np.all(positions <= joint_ranges[:, 1] + 1e-8)
        actual_velocity = np.abs(data.qvel[joint_dofs])
        maximum_joint_velocity[:] = np.maximum(maximum_joint_velocity, actual_velocity)
        assert np.all(actual_velocity <= velocity_limits + 1e-6), (
            f"actual joint velocity {actual_velocity} exceeds {velocity_limits}"
        )
        maximum_path_position_error = max(
            maximum_path_position_error,
            float(np.linalg.norm(data.site_xpos[site_id] - current_desired_position)),
        )
        maximum_path_orientation_error = max(
            maximum_path_orientation_error,
            _rotation_error(
                data.site_xmat[site_id].reshape(3, 3), target_rotation
            ),
        )
        assert maximum_path_position_error <= float(motion_config["position_tolerance"])
        assert maximum_path_orientation_error <= float(
            approach_config["final_orientation_tolerance"]
        )

        for index, body_id in enumerate(tube_body_ids):
            maximum_tube_translation[index] = max(
                maximum_tube_translation[index],
                float(np.linalg.norm(data.xpos[body_id] - initial_tube_positions[index])),
            )
            maximum_tube_rotation[index] = max(
                maximum_tube_rotation[index],
                _rotation_error(
                    data.xmat[body_id].reshape(3, 3),
                    initial_tube_rotations[index],
                ),
            )
        assert data.ctrl[gripper_actuator_id] == pytest.approx(
            initial_gripper_control, abs=1e-12
        )
        assert np.max(maximum_tube_translation) <= translation_tolerance
        assert np.max(maximum_tube_rotation) <= orientation_tolerance

    for desired_height, reference in references:
        desired_position = np.array(
            [grasp_position[0], grasp_position[1], desired_height]
        )
        current_desired_position = desired_position
        command_position = desired_position + position_compensation
        target = world_pose(command_position, command_quaternion)
        for _ in range(int(approach_config["control_updates_per_waypoint"])):
            result = ik.step(data, target, posture_target=reference)
            arm_velocity = np.abs(result.velocity[joint_dofs])
            assert np.all(arm_velocity <= velocity_limits + 1e-9)
            for _ in range(ik.simulation_substeps):
                mujoco.mj_step(model, data)
                mujoco.mj_forward(model, data)
                check_step()

    current_desired_position = grasp_position
    final_command = world_pose(
        grasp_position + position_compensation, command_quaternion
    )
    for _ in range(int(approach_config["settle_updates"])):
        result = ik.step(data, final_command, posture_target=references[-1][1])
        arm_velocity = np.abs(result.velocity[joint_dofs])
        assert np.all(arm_velocity <= velocity_limits + 1e-9)
        for _ in range(ik.simulation_substeps):
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            check_step()

    final_position_error = float(np.linalg.norm(data.site_xpos[site_id] - grasp_position))
    final_orientation_error = _rotation_error(
        data.site_xmat[site_id].reshape(3, 3), target_rotation
    )
    assert final_position_error <= float(approach_config["final_position_tolerance"])
    assert final_orientation_error <= float(approach_config["final_orientation_tolerance"])
    assert minimum_target_tube_clearance > 0.0
    assert maximum_target_tube_force <= 1e-6
    assert minimum_joint_margin >= float(
        robot_config["inverse_kinematics"]["joint_limit_buffer"]
    ) - 1e-6
    assert np.all(maximum_joint_velocity <= velocity_limits + 1e-6)
    assert data.ctrl[gripper_actuator_id] == pytest.approx(
        initial_gripper_control, abs=1e-12
    )
