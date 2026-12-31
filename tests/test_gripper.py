"""Position commands and contact state for the original Panda gripper actuator."""

from pathlib import Path

import mujoco
import pytest

from tubesim.config import load_configs
from tubesim.gripper.controller import set_gripper_position
from tubesim.gripper.grasp_monitor import is_grasp_stable
from tubesim.model.scene_builder import build_scene
from tubesim.simulation.runtime import reset_simulation


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def scene_and_configs():
    configs = load_configs(ROOT / "configs")
    return build_scene(configs, ROOT / "configs"), configs


def test_gripper_position_uses_original_tendon_and_preserves_arm_targets(
    scene_and_configs,
):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "actuator8"
    )
    initial_arm_targets = data.ctrl[:7].copy()

    set_gripper_position(
        model,
        data,
        configs,
        float(configs["gripper"]["actuation"]["design_grasp_opening"]),
    )
    assert data.ctrl[actuator_id] == pytest.approx(0.0)
    assert data.ctrl[:7] == pytest.approx(initial_arm_targets)
    assert model.actuator_trntype[actuator_id] == mujoco.mjtTrn.mjTRN_TENDON

    set_gripper_position(
        model,
        data,
        configs,
        float(configs["gripper"]["actuation"]["max_opening"]),
    )
    finger_joint_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, "finger_joint1"
    )
    finger_low, finger_high = model.jnt_range[finger_joint_id]
    control_low, control_high = model.actuator_ctrlrange[actuator_id]
    target_finger_position = finger_low + (
        configs["gripper"]["actuation"]["max_opening"]
        - configs["gripper"]["actuation"]["design_grasp_opening"]
    ) / 2
    assert data.ctrl[actuator_id] == pytest.approx(
        control_low
        + (target_finger_position - finger_low)
        / (finger_high - finger_low)
        * (control_high - control_low)
    )
    assert data.ctrl[:7] == pytest.approx(initial_arm_targets)


def test_gripper_rejects_unrepresentable_openings(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    actuation = configs["gripper"]["actuation"]

    with pytest.raises(ValueError, match="compiled finger limits"):
        set_gripper_position(
            model,
            data,
            configs,
            float(actuation["design_grasp_opening"]) - 1e-4,
        )
    with pytest.raises(ValueError, match="configured limits"):
        set_gripper_position(
            model,
            data,
            configs,
            float(actuation["max_opening"]) + 1e-4,
        )


def test_compiled_gripper_uses_validated_stiffness_and_collision_selection(
    scene_and_configs,
):
    scene, configs = scene_and_configs
    model = scene.model
    assert configs["gripper"]["actuation"]["position_stiffness"] == pytest.approx(
        200.0
    )
    assert "max_force" not in configs["gripper"]["actuation"]
    assert configs["gripper"]["grasp_monitoring"]["min_contact_force"] == pytest.approx(
        0.10
    )
    actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "actuator8"
    )
    assert model.actuator_trntype[actuator_id] == mujoco.mjtTrn.mjTRN_TENDON
    assert model.actuator_biasprm[actuator_id, 1] == pytest.approx(-200.0)
    assert model.actuator_biasprm[actuator_id, 2] == pytest.approx(-10.0)
    assert model.actuator_ctrlrange[actuator_id] == pytest.approx([0.0, 255.0])
    assert model.actuator_forcerange[actuator_id] == pytest.approx([-100.0, 100.0])

    native_finger_meshes = []
    for geom_id in range(model.ngeom):
        if model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        body_id = int(model.geom_bodyid[geom_id])
        body_name = mujoco.mj_id2name(
            model, mujoco.mjtObj.mjOBJ_BODY, body_id
        )
        mesh_name = mujoco.mj_id2name(
            model, mujoco.mjtObj.mjOBJ_MESH, int(model.geom_dataid[geom_id])
        )
        if body_name in {"left_finger", "right_finger"} and mesh_name == "finger_0":
            native_finger_meshes.append((body_name, geom_id))

    assert len(native_finger_meshes) == 4
    for _, geom_id in native_finger_meshes:
        assert model.geom_contype[geom_id] == 0
        assert model.geom_conaffinity[geom_id] == 0
        assert model.geom_rgba[geom_id, 3] > 0.0
    for body_name in ("left_finger", "right_finger"):
        assert sum(name == body_name for name, _ in native_finger_meshes) == 2

    v_face_ids = [
        geom_id
        for geom_id in range(model.ngeom)
        if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or "")
        .startswith(("left_finger_v_contact_", "right_finger_v_contact_"))
    ]
    assert len(v_face_ids) == 4
    assert all(model.geom_contype[geom_id] != 0 for geom_id in v_face_ids)
    assert all(model.geom_conaffinity[geom_id] != 0 for geom_id in v_face_ids)
def test_open_fingers_do_not_report_a_stable_grasp(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    tube_body_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, scene.tube_placements[0].body_name
    )
    mujoco.mj_forward(model, data)

    assert not is_grasp_stable(
        model,
        data,
        tube_body_id,
        min_contacts=int(configs["gripper"]["grasp_monitoring"]["min_contacts"]),
        min_force=float(configs["gripper"]["grasp_monitoring"]["min_contact_force"]),
    )
