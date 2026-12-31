"""Sort every tube from the input rack into its category rack."""

from __future__ import annotations

from typing import Any, Callable

import mujoco
import numpy as np

from tubesim.gripper.controller import set_gripper_position
from tubesim.planning.trajectory import minimum_jerk_fraction
from tubesim.robot.arm_controller import set_arm_position_targets
from tubesim.robot.robot_state import arm_joint_ids
from tubesim.simulation.runtime import reset_simulation


class Sorter:
    verbose = True

    def __init__(self, scene: Any, configs: dict, on_step: Callable[[], None] | None = None):
        self.scene, self.configs, self.on_step = scene, configs, on_step
        self.model = m = scene.model
        self.data = mujoco.MjData(m)
        self.scratch = mujoco.MjData(m)
        reset_simulation(scene, self.data, configs)
        joints = arm_joint_ids(m)
        self.qadr = [int(m.jnt_qposadr[j]) for j in joints]
        self.dadr = [int(m.jnt_dofadr[j]) for j in joints]
        self.lo = m.jnt_range[list(joints), 0] + 0.01
        self.hi = m.jnt_range[list(joints), 1] - 0.01
        self.site = mujoco.mj_name2id(
            m, mujoco.mjtObj.mjOBJ_SITE, configs["robot"]["robot"]["end_effector_site"])
        quat = np.array(configs["robot"]["grasp_approach"]["target_quaternion_wxyz"], float)
        mat = np.zeros(9)
        mujoco.mju_quat2Mat(mat, quat)
        self.rot = mat.reshape(3, 3)
        self.q = self.data.qpos[self.qadr].copy()
        mujoco.mj_forward(m, self.data)
        self.tcp = self.data.site_xpos[self.site].copy()

    def solve(self, position: np.ndarray) -> np.ndarray:
        """Damped least-squares IK, warm-started from the last command."""
        m, d = self.model, self.scratch
        d.qpos[:] = self.data.qpos
        q = self.q.copy()
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        home = np.array(self.configs["robot"]["workspace"]["home_position"])
        for _ in range(200):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            rot = d.site_xmat[self.site].reshape(3, 3)
            err = np.r_[position - d.site_xpos[self.site],
                        0.5 * sum(np.cross(rot[:, i], self.rot[:, i]) for i in range(3))]
            if np.linalg.norm(err) < 1e-5:
                return q
            mujoco.mj_jacSite(m, d, jp, jr, self.site)
            jac = np.vstack((jp, jr))[:, self.dadr]
            inv = jac.T @ np.linalg.inv(jac @ jac.T + 1e-6 * np.eye(6))
            null = (np.eye(7) - inv @ jac) @ (home - q)
            q = np.clip(q + inv @ err + 0.05 * null, self.lo, self.hi)
        raise RuntimeError(f"IK did not converge for {position}")

    def step(self, count: int) -> None:
        for _ in range(count):
            # Gravity compensation, as a real Panda controller does.
            self.data.qfrc_applied[self.dadr] = self.data.qfrc_bias[self.dadr]
            mujoco.mj_step(self.model, self.data)
            if self.on_step:
                self.on_step()

    def command(self, position: np.ndarray) -> None:
        self.q = self.solve(position)
        set_arm_position_targets(self.model, self.data, self.q, 0.01)

    def move(self, target: np.ndarray, speed: float) -> None:
        """Straight-line minimum-jerk TCP move."""
        start = self.tcp.copy()
        duration = max(0.5, float(np.linalg.norm(target - start)) / speed)
        n = int(duration / 0.01)
        for i in range(1, n + 1):
            self.command(start + (target - start) * minimum_jerk_fraction(i / n))
            self.step(5)
        self.tcp = target.copy()
        self.step(150)

    def grip(self, width: float, seconds: float = 1.0) -> None:
        set_gripper_position(self.model, self.data, self.configs, width)
        self.step(int(seconds / self.model.opt.timestep))

    def body_pos(self, name: str) -> np.ndarray:
        body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        return self.data.xpos[body].copy()

    def sort_tube(self, tube: Any, slot: np.ndarray) -> None:
        cfg = self.configs["gripper"]
        opening = cfg["actuation"]
        grasp_z = cfg["v_groove_geometry"]["grasp_center_from_body_bottom"]
        travel_z = 0.24  # carried tube bottom stays well above every rack
        grasp = self.body_pos(tube.body_name) + [0, 0, grasp_z]
        above = np.array([grasp[0], grasp[1], travel_z])
        self.grip(opening["max_opening"], 0.3)
        self.move(above, 0.20)
        self.move(grasp, 0.05)
        self.grip(opening["design_grasp_opening"])
        self.move(above, 0.05)
        over = np.array([slot[0], slot[1], travel_z])
        self.move(over, 0.15)
        # Cancel whatever offset the tube picked up while being grasped.
        offset = self.body_pos(tube.body_name)[:2] - over[:2]
        over = over - [offset[0], offset[1], 0]
        self.move(over, 0.05)
        place = np.array([over[0], over[1], slot[2] + grasp_z + 0.0005])
        self.move(place, 0.05)
        self.grip(opening["max_opening"])
        self.move(over, 0.05)

    def run(self) -> list[dict]:
        layout = self.scene.rack_layout
        racks = {r["category"]: r["name"] for r in self.configs["rack"]["racks"]["outputs"]}
        used: dict[str, int] = {}
        plan = []
        for tube in self.scene.tube_placements:
            name = racks[tube.category]
            index = used.get(name, 0)
            used[name] = index + 1
            slot = np.array(layout.positions[name], float) + np.array(layout.holes[name][index], float)
            plan.append((tube, name, slot))
        results = []
        for tube, rack, slot in plan:
            self.sort_tube(tube, slot)
            results.append(self.check(tube, rack, slot))
            if self.verbose:
                print(results[-1], flush=True)
        return [self.check(*item) for item in plan]

    def check(self, tube: Any, rack: str, slot: np.ndarray) -> dict:
        body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, tube.body_name)
        pos = self.data.xpos[body]
        tilt = float(np.degrees(np.arccos(np.clip(self.data.xmat[body][8], -1, 1))))
        xy = float(np.linalg.norm(pos[:2] - slot[:2]) * 1000)
        z = float((pos[2] - slot[2]) * 1000)
        return {"tube": tube.body_name, "rack": rack, "xy_mm": round(xy, 2),
                "z_mm": round(z, 2), "tilt_deg": round(tilt, 2),
                "ok": bool(xy < 2 and abs(z) < 3 and tilt < 5)}


def run_sort(scene: Any, configs: dict, headless: bool) -> int:
    """Run the full sort, with or without the viewer. Exit code 0 if all pass."""
    if headless:
        results = Sorter(scene, configs).run()
    else:
        import time

        import mujoco.viewer

        sorter = Sorter(scene, configs)
        with mujoco.viewer.launch_passive(sorter.model, sorter.data) as viewer:
            count = 0

            def sync() -> None:
                nonlocal count
                count += 1
                if count % 16 == 0:
                    viewer.sync()
                    time.sleep(0.004)

            sorter.on_step = sync
            results = sorter.run()
    passed = sum(item["ok"] for item in results)
    print(f"Sorted {passed}/{len(results)} tubes")
    return 0 if passed == len(results) else 1
