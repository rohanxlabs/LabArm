"""Live-state Mink differential IK for the seven Panda arm joints."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import mink
import mujoco
import numpy as np
from mink.constants import dof_width

from tubesim.robot.arm_controller import set_arm_position_targets
from tubesim.robot.robot_state import arm_joint_ids


@dataclass(frozen=True)
class IKStep:
    """One live-state differential IK result."""

    velocity: np.ndarray
    arm_targets: np.ndarray


def world_pose(position: np.ndarray, quaternion_wxyz: np.ndarray) -> mink.SE3:
    """Build an absolute world-frame target transform from WXYZ quaternion and position."""
    position = np.asarray(position, dtype=float)
    quaternion = np.asarray(quaternion_wxyz, dtype=float)
    if position.shape != (3,) or quaternion.shape != (4,):
        raise ValueError("world pose requires position (3,) and WXYZ quaternion (4,)")
    if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
        raise ValueError("world pose values must be finite")
    norm = float(np.linalg.norm(quaternion))
    if norm <= 1e-12:
        raise ValueError("world pose quaternion must be nonzero")
    rotation = mink.SO3(quaternion / norm)
    return mink.SE3.from_rotation_and_translation(rotation, position)


class DifferentialIK:
    """Mink task and limits; every solve is synchronized to live MuJoCo qpos."""

    def __init__(
        self,
        model: mujoco.MjModel,
        configs: dict[str, dict[str, Any]],
    ) -> None:
        self.model = model
        self.configs = configs
        robot_config = configs["robot"]
        ik_config = robot_config["inverse_kinematics"]
        site_name = robot_config["robot"]["end_effector_site"]
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name) < 0:
            raise ValueError(f"missing configured end-effector site {site_name!r}")
        self.site_name = site_name
        self.dt = float(robot_config["control"]["velocity_integration_dt"])
        simulation_dt = float(configs["simulation"]["simulation"]["timestep"])
        if self.dt <= 0.0 or self.dt < simulation_dt:
            raise ValueError("Mink integration period must be at least one simulation step")
        substeps = self.dt / simulation_dt
        if not np.isclose(substeps, round(substeps), atol=1e-9):
            raise ValueError("Mink integration period must be an integer number of MuJoCo steps")
        self.simulation_substeps = int(round(substeps))
        self.solver = str(ik_config["qp_solver"])
        self.damping = float(ik_config["damping"])
        self.task = mink.FrameTask(
            frame_name=site_name,
            frame_type="site",
            position_cost=float(ik_config["position_cost"]),
            orientation_cost=float(ik_config["orientation_cost"]),
            gain=float(ik_config["step_size"]),
            lm_damping=float(ik_config["damping"]),
        )
        self.configuration_limit = mink.ConfigurationLimit(model, gain=0.95)
        velocities = {
            f"joint{index}": [float(value)]
            for index, value in enumerate(robot_config["control"]["max_velocities"], start=1)
        }
        if len(velocities) != 7:
            raise ValueError("exactly seven Panda arm velocity limits are required")
        self.velocity_limit = mink.VelocityLimit(model, velocities=velocities)
        self.posture_task = mink.PostureTask(
            model,
            cost=float(ik_config["posture_cost"]),
        )
        arm_dofs = {
            dof
            for joint_id in arm_joint_ids(model)
            for dof in range(
                int(model.jnt_dofadr[joint_id]),
                int(model.jnt_dofadr[joint_id]) + dof_width(int(model.jnt_type[joint_id])),
            )
        }
        frozen_dofs: list[int] = []
        self.frozen_joint_names: list[str] = []
        for joint_id in range(model.njnt):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            if name is None:
                raise ValueError(f"compiled model has unnamed joint at id {joint_id}")
            dof_start = int(model.jnt_dofadr[joint_id])
            dofs = list(range(dof_start, dof_start + dof_width(int(model.jnt_type[joint_id]))))
            if not set(dofs).issubset(arm_dofs):
                self.frozen_joint_names.append(name)
                frozen_dofs.extend(dofs)
        if set(frozen_dofs) != set(range(model.nv)).difference(arm_dofs):
            raise ValueError("non-arm DOF freeze map does not cover the compiled model")
        self.frozen_dofs = tuple(frozen_dofs)
        self.freeze_task = mink.DofFreezingTask(model, dof_indices=self.frozen_dofs)

    def step(
        self,
        data: mujoco.MjData,
        target_world: mink.SE3,
        posture_target: np.ndarray | None = None,
    ) -> IKStep:
        """Solve from live MuJoCo state, integrate one step, and command arm servos."""
        configuration = mink.Configuration(self.model, q=data.qpos.copy())
        configuration.check_limits(safety_break=True)
        self.task.set_target(target_world)
        tasks: list[mink.Task] = [self.task]
        if posture_target is not None:
            posture_target = np.asarray(posture_target, dtype=float)
            if posture_target.shape != (self.model.nq,) or not np.isfinite(posture_target).all():
                raise ValueError("Mink posture target must be a finite full-model qpos vector")
            self.posture_task.set_target(posture_target)
            tasks.append(self.posture_task)
        try:
            velocity = mink.solve_ik(
                configuration=configuration,
                tasks=tasks,
                dt=self.dt,
                solver=self.solver,
                damping=self.damping,
                safety_break=True,
                limits=[self.configuration_limit, self.velocity_limit],
                constraints=[self.freeze_task],
            )
        except Exception as exc:
            raise RuntimeError(f"Mink differential IK failed: {exc}") from exc
        if velocity.shape != (self.model.nv,) or not np.isfinite(velocity).all():
            raise RuntimeError("Mink returned an invalid full-model velocity vector")
        if self.frozen_dofs and not np.allclose(velocity[list(self.frozen_dofs)], 0.0, atol=1e-9):
            raise RuntimeError("Mink returned nonzero velocity for frozen non-arm DOFs")
        configuration.integrate_inplace(velocity, self.dt)
        targets = np.array(
            [
                configuration.data.qpos[self.model.jnt_qposadr[joint_id]]
                for joint_id in arm_joint_ids(self.model)
            ],
            dtype=float,
        )
        buffer = float(self.configs["robot"]["inverse_kinematics"]["joint_limit_buffer"])
        targets = set_arm_position_targets(self.model, data, targets, buffer)
        return IKStep(velocity=velocity, arm_targets=targets)
