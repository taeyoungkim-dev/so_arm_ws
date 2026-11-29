"""큐브 쌓기 보상·성공 판정 (최소 구현)."""
from __future__ import annotations

import numpy as np

from so_arm_rl.datatypes import Plan, Raw, Task, TaskFlags
from so_arm_rl.tasks.base import BaseTask


class StackTask(BaseTask):
    name = 'stack'

    def _update_flags_and_phase(
        self, raw: Raw, plan: Plan, prev: Task, ee: np.ndarray,
    ) -> Task:
        assert plan.base is not None
        top, base = raw.cubes[plan.moving], raw.cubes[plan.base]
        flags = TaskFlags(
            grasped=prev.flags.grasped,
            lifted=prev.flags.lifted,
            in_goal=prev.flags.in_goal,
            released=prev.flags.released,
        )
        th = self.th
        xy = np.linalg.norm(ee[:2] - top.p[:2])
        open_frac = self._gripper_openness(float(raw.q[5]))
        if xy < th['grasp_xy'] and abs(ee[2] - top.p[2]) < th['grasp_z'] and open_frac < 0.5:
            flags.grasped = True
        if flags.grasped and top.p[2] > th['lift_z']:
            flags.lifted = True

        aligned = np.linalg.norm(top.p[:2] - base.p[:2]) < 0.02
        height_ok = abs(top.p[2] - (base.p[2] + 0.03)) < 0.015
        if aligned and height_ok:
            flags.in_goal = True
        if flags.in_goal and open_frac > th['release_open_frac'] and np.linalg.norm(ee - top.p) > th['ee_retract']:
            flags.released = True

        if not flags.grasped:
            phase = 'approach'
        elif not flags.lifted:
            phase = 'grasp'
        elif not flags.in_goal:
            phase = 'carry'
        else:
            phase = 'place'

        mem = dict(prev.memory)
        mem['prev_align'] = float(np.linalg.norm(top.p[:2] - base.p[:2]))
        mem['prev_height_err'] = float(abs(top.p[2] - (base.p[2] + 0.03)))
        return Task(
            reward=0.0, success=False, failed=False, phase=phase,
            hold_s=prev.hold_s, flags=flags, memory=mem)

    def _compute_reward(
        self, raw: Raw, plan: Plan, prev: Task, nxt: Task, ee: np.ndarray,
    ) -> float:
        assert plan.base is not None
        top, base = raw.cubes[plan.moving], raw.cubes[plan.base]
        w = self.w
        r = -w['step_penalty']
        align = float(np.linalg.norm(top.p[:2] - base.p[:2]))
        herr = float(abs(top.p[2] - (base.p[2] + 0.03)))
        r += w['carry'] * self._dist_improve(prev.memory.get('prev_align'), align)
        r += w['carry'] * self._dist_improve(prev.memory.get('prev_height_err'), herr)
        if nxt.flags.released and not prev.flags.released:
            r += w['place_bonus']
        return r

    def _success_or_fail(
        self, raw: Raw, plan: Plan, nxt: Task, ee: np.ndarray, prev: Task,
    ) -> tuple[bool, bool, float]:
        assert plan.base is not None
        top, base = raw.cubes[plan.moving], raw.cubes[plan.base]
        th = self.th
        base_on_floor = base.p[2] < 0.03
        aligned = np.linalg.norm(top.p[:2] - base.p[:2]) < 0.02
        height_ok = abs(top.p[2] - (base.p[2] + 0.03)) < 0.015
        still = (
            np.linalg.norm(top.v) < th['still_vel']
            and np.linalg.norm(base.v) < th['still_vel']
        )
        open_frac = self._gripper_openness(float(raw.q[5]))
        ok = (
            base_on_floor and aligned and height_ok and still
            and open_frac > th['release_open_frac']
            and np.linalg.norm(ee - top.p) > th['ee_retract']
        )
        hold = prev.hold_s + self.dt if ok else 0.0
        success = hold >= th['stack_hold_s']
        failed = top.p[2] < -0.02
        return success, failed, float(hold)
