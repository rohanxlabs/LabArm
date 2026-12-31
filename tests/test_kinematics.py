"""Live-state Mink differential IK and non-arm DOF freezing tests."""

from pathlib import Path

import mujoco
import mink
import numpy as np
import pytest
from mink.constants import dof_width

from tubesim.config import load_configs
from tubesim.model.scene_builder import build_scene
from tubesim.planning.ik import DifferentialIK, world_pose
from tubesim.robot.robot_state import arm_joint_ids
from tubesim.simulation.runtime import reset_simulation


@pytest.fixture(scope="module")
def scene_and_configs():
    root = Path(__file__).resolve().parents[1]
    configs = load_configs(root / "configs")
    return build_scene(configs, root / "configs"), configs


def test_differential_ik_freezes_fingers_and_every_tube_dof(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    ik = DifferentialIK(model, configs)
    arm_dofs = {
        dof
        for joint_id in arm_joint_ids(model)
        for dof in range(
            int(model.jnt_dofadr[joint_id]),
            int(model.jnt_dofadr[joint_id]) + dof_width(int(model.jnt_type[joint_id])),
        )
    }
    expected_frozen: set[int] = set()
    for name in ("finger_joint1", "finger_joint2", *(f"tube_{i:02d}_free" for i in range(8))):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        assert joint_id >= 0
        start = int(model.jnt_dofadr[joint_id])
        expected_frozen.update(
            range(start, start + dof_width(int(model.jnt_type[joint_id])))
        )
    assert set(ik.frozen_dofs) == set(range(model.nv)) - arm_dofs
    assert expected_frozen.issubset(set(ik.frozen_dofs))
    assert {"finger_joint1", "finger_joint2"}.issubset(set(ik.frozen_joint_names))

    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    current_site = data.site_xpos[0].copy()
    target = world_pose(current_site + np.array([0.001, 0.0, 0.0]), np.array([1.0, 0, 0, 0]))
    result = ik.step(data, target)
    assert result.velocity.shape == (model.nv,)
    assert np.isfinite(result.velocity).all()
    assert np.allclose(result.velocity[list(ik.frozen_dofs)], 0.0, atol=1e-9)
    arm_velocity = np.array([result.velocity[model.jnt_dofadr[jid]] for jid in arm_joint_ids(model)])
    assert np.all(np.abs(arm_velocity) <= np.asarray(configs["robot"]["control"]["max_velocities"]) + 1e-9)


def test_each_mink_update_uses_current_mujoco_qpos(scene_and_configs, monkeypatch):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    joint_id = arm_joint_ids(model)[0]
    data.qpos[model.jnt_qposadr[joint_id]] += 0.02
    mujoco.mj_forward(model, data)
    live_qpos = data.qpos.copy()
    ik = DifferentialIK(model, configs)
    target = world_pose(data.site_xpos[0].copy(), np.array([1.0, 0.0, 0.0, 0.0]))
    captured: list[np.ndarray] = []

    def fake_solve(configuration, **kwargs):
        captured.append(configuration.data.qpos.copy())
        return np.zeros(model.nv)

    monkeypatch.setattr(mink, "solve_ik", fake_solve)
    ik.step(data, target)
    assert len(captured) == 1
    assert np.array_equal(captured[0], live_qpos)
