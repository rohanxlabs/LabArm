"""Robot state, actuator mapping, and world-frame tool orientation tests."""

import mujoco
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
    assert tcp_rotation @ np.array([0.0, 1.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0], abs=1e-5)
    for finger in ("left_finger", "right_finger"):
        finger_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, finger)
        for side in ("negative_x", "positive_x"):
            geom_id = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_GEOM, f"{finger}_v_contact_{side}"
            )
            assert geom_id >= 0
            assert model.geom_bodyid[geom_id] == finger_id
            # The V face boxes rotate about their local Z axis, preserving the tube axis.
            face_tube_axis = data.geom_xmat[geom_id].reshape(3, 3)[:, 2]
            assert face_tube_axis == pytest.approx([0.0, 0.0, 1.0], abs=1e-5)
