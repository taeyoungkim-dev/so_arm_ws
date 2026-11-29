"""Pick-and-place 보상·성공 판정."""
from __future__ import annotations

import numpy as np

from so_arm_rl.datatypes import Plan, Raw, Task, TaskFlags
from so_arm_rl.tasks.base import BaseTask


class PickPlaceTask(BaseTask):
    name = 'pick_place'

    def _update_flags_and_phase(
        self, raw: Raw, plan: Plan, prev: Task, ee: np.ndarray,
    ) -> Task:
        cube = raw.cubes[plan.moving]
        th = self.th
        flags = TaskFlags(
            grasped=prev.flags.grasped,
            lifted=prev.flags.lifted,
            in_goal=prev.flags.in_goal,
            released=prev.flags.released,
        )
        xy = np.linalg.norm(ee[:2] - cube.p[:2])
        z = abs(ee[2] - cube.p[2])
        open_frac = self._gripper_openness(float(raw.q[5]))

        if xy < th['grasp_xy'] and z < th['grasp_z'] and open_frac < 0.5:
            flags.grasped = True
        if flags.grasped and cube.p[2] > th['lift_z']:
            flags.lifted = True

        in_tray = self._cube_in_tray(cube.p, plan)
        on_floor = abs(cube.p[2] - (plan.tray.floor_z + 0.015)) < th['on_floor_z_tol']
        if in_tray and on_floor:
            flags.in_goal = True

        ee_far = np.linalg.norm(ee - cube.p) > th['ee_retract']
        if flags.in_goal and open_frac > th['release_open_frac'] and ee_far:
            flags.released = True

        if not flags.grasped:
            phase = 'approach'
        elif not flags.lifted:
            phase = 'grasp'
        elif not flags.in_goal:
            phase = 'carry' if cube.p[2] > th['lift_z'] else 'lift'
        elif not flags.released:
            phase = 'place'
        else:
            phase = 'place'

        mem = dict(prev.memory)
        mem['prev_ee_cube'] = float(np.linalg.norm(ee - cube.p))
        mem['prev_cube_goal'] = float(np.linalg.norm(cube.p - plan.goal_xyz))
        if flags.lifted:
            mem['lifted_once'] = True
        return Task(
            reward=0.0, success=False, failed=False, phase=phase,
            hold_s=prev.hold_s, flags=flags, memory=mem)

    def _compute_reward(
        self, raw: Raw, plan: Plan, prev: Task, nxt: Task, ee: np.ndarray,
    ) -> float:
        cube = raw.cubes[plan.moving]
        w = self.w
        r = -w['step_penalty']
        d_ee = float(np.linalg.norm(ee - cube.p))
        d_goal = float(np.linalg.norm(cube.p - plan.goal_xyz))
        r += w['approach'] * self._dist_improve(prev.memory.get('prev_ee_cube'), d_ee)
        r -= w.get('approach_abs', 0.0) * d_ee
        if nxt.flags.lifted and not prev.flags.lifted:
            r += w['lift_bonus']
        if nxt.flags.lifted:
            r += w['carry'] * self._dist_improve(prev.memory.get('prev_cube_goal'), d_goal)
        if nxt.flags.released and not prev.flags.released:
            r += w['place_bonus']
        return r

    def _success_or_fail(
        self, raw: Raw, plan: Plan, nxt: Task, ee: np.ndarray, prev: Task,
    ) -> tuple[bool, bool, float]:
        cube = raw.cubes[plan.moving]
        th = self.th
        lifted_once = bool(nxt.memory.get('lifted_once', False))
        in_tray = self._cube_in_tray(cube.p, plan)
        on_floor = abs(cube.p[2] - (plan.tray.floor_z + 0.015)) < th['on_floor_z_tol']
        still = (
            np.linalg.norm(cube.v) < th['still_vel']
            and float(np.max(np.abs(raw.dq))) < th['still_dq']
        )
        ok = (
            lifted_once and in_tray and on_floor and nxt.flags.released and still
        )
        hold = prev.hold_s + self.dt if ok else 0.0
        success = hold >= th['hold_s']
        failed = False
        # 복구 불가: 큐브가 작업 영역 밖으로 크게 벗어남
        if cube.p[2] < -0.02 or abs(cube.p[0]) > 0.6 or abs(cube.p[1]) > 0.5:
            failed = True
            hold = 0.0
        return success, failed, float(hold)

    @staticmethod
    def _cube_in_tray(p: np.ndarray, plan: Plan) -> bool:
        margin = 0.005
        half = plan.tray.inner / 2.0 - margin
        return (
            abs(p[0] - plan.tray.center[0]) < half[0]
            and abs(p[1] - plan.tray.center[1]) < half[1]
        )
