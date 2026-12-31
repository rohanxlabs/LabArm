"""Robot state, actuator mapping, and world-frame tool orientation tests."""

import mujoco
import mujoco_menagerie
import numpy as np
import pytest

from tubesim.config import load_configs
from tubesim.model.scene_builder import build_scene
from tubesim.robot.arm_controller import set_arm_position_targets
from tubesim.robot.robot_state import arm_actuator_ids, arm_joint_ids, read_arm_state
from tubesim.planning.ik import world_pose


@pytest.fixture(scope="module")
def scene_and_configs():
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    configs = load_configs(root / "configs")
    return build_scene(configs, root / "configs"), configs


def test_home_state_and_original_arm_actuator_mapping(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    from tubesim.simulation.runtime import reset_simulation

    reset_simulation(scene, data, configs)
    assert read_arm_state(model, data).position == pytest.approx(
        configs["robot"]["workspace"]["home_position"]
    )
    assert arm_actuator_ids(model) == tuple(range(7))
    for index, joint_id in enumerate(arm_joint_ids(model)):
        assert model.actuator_trntype[index] == mujoco.mjtTrn.mjTRN_JOINT
        assert model.actuator_trnid[index, 0] == joint_id
    assert model.nu == 8 and model.ntendon == 1 and model.neq == 1
    tendon_control = float(data.ctrl[7])
    targets = np.asarray(configs["robot"]["workspace"]["home_position"]) + 0.01
    set_arm_position_targets(model, data, targets, joint_limit_buffer=0.0)
    assert data.ctrl[:7] == pytest.approx(targets)
    assert data.ctrl[7] == tendon_control


def test_world_tcp_target_axes_and_upright_fingertip_geometry(scene_and_configs):
    scene, configs = scene_and_configs
    orientation = np.asarray(configs["robot"]["motion_demo"]["target_quaternion_wxyz"])
    tube_position = np.asarray(scene.tube_placements[0].position)
    height = configs["robot"]["motion_demo"]["approach_waypoints"][-1][
        "tcp_height_from_tube_body_bottom"
    ]
    target = world_pose(tube_position + np.array([0.0, 0.0, height]), orientation)
    rotation = target.rotation().as_matrix()
    assert rotation @ np.array([0.0, 0.0, 1.0]) == pytest.approx([0.0, 0.0, 1.0])
    assert rotation @ np.array([0.0, 1.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0])
    assert np.linalg.det(rotation) == pytest.approx(1.0)

    model = scene.model
    data = mujoco.MjData(model)
    from tubesim.simulation.runtime import reset_simulation

    reset_simulation(scene, data, configs)
    approach_joints = np.asarray(
        configs["robot"]["motion_demo"]["approach_waypoints"][-1]["joint_positions"]
    )
    for joint_id, position in zip(arm_joint_ids(model), approach_joints, strict=True):
        data.qpos[model.jnt_qposadr[joint_id]] = position
    mujoco.mj_forward(model, data)
    tcp_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "labarm_tcp")
    tcp_rotation = data.site_xmat[tcp_id].reshape(3, 3)
    assert tcp_rotation @ np.array([0.0, 0.0, 1.0]) == pytest.approx([0.0, 0.0, 1.0], abs=1e-5)
    assert tcp_rotation @ np.array([0.0, 1.0, 0.0]) == pytest.approx(
        [0.0, 1.0, 0.0], abs=2e-5
    )
    for finger in ("left_finger", "right_finger"):
        finger_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, finger)
        for side in ("negative_x", "positive_x"):
            geom_id = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_GEOM, f"{finger}_v_contact_{side}"
            )
            assert geom_id >= 0
            assert model.geom_bodyid[geom_id] == finger_id
            # The finger-local +Z axis runs down from the hand along the tube.
            face_tube_axis = data.geom_xmat[geom_id].reshape(3, 3)[:, 2]
            assert face_tube_axis == pytest.approx([0.0, 0.0, -1.0], abs=1e-5)


def test_tcp_mounting_transform_matches_stock_pad_and_finger_axes(scene_and_configs):
    scene, configs = scene_and_configs
    tcp_config = configs["layout"]["frames"]["tcp_P"]
    assert tcp_config["translation"] == pytest.approx([0.0, 0.0, 0.1029])
    assert tcp_config["quaternion_wxyz"] == pytest.approx([0.0, 1.0, 0.0, 0.0])

    source = mujoco_menagerie.load("franka_emika_panda", entry="panda")
    left_id = mujoco.mj_name2id(source, mujoco.mjtObj.mjOBJ_BODY, "left_finger")
    pad_geoms = [
        geom_id for geom_id in range(source.ngeom)
        if source.geom_bodyid[geom_id] == left_id
        and source.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_BOX
        and source.geom_contype[geom_id] != 0
    ]
    pad_id = max(pad_geoms, key=lambda geom_id: np.prod(source.geom_size[geom_id]))
    pad_center_z = source.body_pos[left_id, 2] + source.geom_pos[pad_id, 2]
    assert tcp_config["translation"][2] == pytest.approx(pad_center_z)

    model = scene.model
    data = mujoco.MjData(model)
    from tubesim.simulation.runtime import reset_simulation

    reset_simulation(scene, data, configs)
    hand_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "hand")
    tcp_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "labarm_tcp")
    expected_hand_to_tcp_rotation = np.diag([1.0, -1.0, -1.0])
    hand_rotation = data.xmat[hand_id].reshape(3, 3)
    tcp_rotation = data.site_xmat[tcp_id].reshape(3, 3)
    assert model.site_pos[tcp_id] == pytest.approx(tcp_config["translation"])
    assert model.site_quat[tcp_id] == pytest.approx(tcp_config["quaternion_wxyz"])
    assert data.site_xpos[tcp_id] == pytest.approx(
        data.xpos[hand_id] + hand_rotation @ np.asarray(tcp_config["translation"])
    )
    assert tcp_rotation == pytest.approx(hand_rotation @ expected_hand_to_tcp_rotation)
    assert tcp_rotation[:, 2] == pytest.approx([0.0, 0.0, 1.0], abs=1e-5)
    assert tcp_rotation[:, 1] == pytest.approx([0.0, 1.0, 0.0], abs=5e-4)

    finger_positions = {}
    for finger in ("left_finger", "right_finger"):
        finger_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, finger)
        finger_positions[finger] = data.xpos[finger_id]
        finger_axis = data.xmat[finger_id].reshape(3, 3)[:, 2]
        assert finger_axis == pytest.approx(-tcp_rotation[:, 2], abs=1e-5)
    jaw_axis = finger_positions["right_finger"] - finger_positions["left_finger"]
    jaw_axis /= np.linalg.norm(jaw_axis)
    assert jaw_axis == pytest.approx(tcp_rotation[:, 1], abs=1e-5)
