#!/usr/bin/env python3
"""Run one differential IK step with the QP solver selected in robot.yaml."""

from pathlib import Path

import mink
import mujoco
import mujoco_menagerie
import numpy as np
import yaml
from mink.tasks import FrameTask


def main() -> None:
    """Load the Panda model and solve a small hand-frame target with Mink."""
    project_root = Path(__file__).resolve().parent
    robot_config = yaml.safe_load(
        (project_root / "configs" / "robot.yaml").read_text(encoding="utf-8")
    )
    solver = robot_config["inverse_kinematics"]["qp_solver"]
    dt = float(robot_config["control"]["velocity_integration_dt"])

    model = mujoco_menagerie.load("franka_emika_panda")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    configuration = mink.Configuration(model, q=data.qpos.copy())

    # The unmodified Menagerie model has no sites; use its existing hand body.
    frame_name = "hand"
    frame_type = "body"
    current = configuration.get_transform_frame_to_world(frame_name, frame_type)
    target = mink.SE3.from_rotation_and_translation(
        current.rotation(),
        current.translation() + np.array([0.005, 0.0, 0.0]),
    )
    task = FrameTask(
        frame_name=frame_name,
        frame_type=frame_type,
        position_cost=np.ones(3),
        orientation_cost=np.ones(3),
    )
    task.set_target(target)

    velocity = mink.solve_ik(configuration, [task], dt=dt, solver=solver)
    if velocity.shape != (model.nv,) or not np.all(np.isfinite(velocity)):
        raise RuntimeError(f"Mink returned invalid joint velocity: {velocity!r}")

    print(
        f"Mink differential IK passed: solver={solver}, dt={dt:g} s, "
        f"nv={model.nv}, velocity norm={np.linalg.norm(velocity):.6g} rad/s"
    )


if __name__ == "__main__":
    main()
