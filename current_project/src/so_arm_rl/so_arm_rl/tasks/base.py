"""작업 공통 인터페이스와 단계/플래그 갱신."""
from __future__ import annotations

from typing import Any, Dict, Optional

import numpy as np

from so_arm_rl.datatypes import Plan, Raw, Task, TaskFlags
from so_arm_rl.kinematics import Kinematics

DEFAULT_THRESHOLDS = {
    'grasp_xy': 0.03,
    'grasp_z': 0.04,
    'lift_z': 0.04,
    'tray_margin': 0.005,
    'on_floor_z_tol': 0.015,
    'release_open_frac': 0.3,
    'still_vel': 0.05,
    'still_dq': 0.2,
    'hold_s': 0.5,
    'stack_hold_s': 2.0,
    'ee_retract': 0.06,
}

DEFAULT_REWARD_WEIGHTS = {
    'approach': 1.0,
    'approach_abs': 0.5,  # 매 스텝 -distance (개선량만으로는 신호가 약함)
    'lift_bonus': 1.0,
    'carry': 1.0,
    'place_bonus': 5.0,
    'step_penalty': 0.01,
}


class BaseTask:
    name = 'base'

    def __init__(
        self,
        thresholds: Optional[dict] = None,
        reward_weights: Optional[dict] = None,
        kinematics: Optional[Kinematics] = None,
        dt: float = 0.1,
    ):
        self.th = {**DEFAULT_THRESHOLDS, **(thresholds or {})}
        self.w = {**DEFAULT_REWARD_WEIGHTS, **(reward_weights or {})}
        self.kin = kinematics
        self.dt = float(dt)
        self._task = Task()

    def reset(self) -> Task:
        self._task = Task()
        return self._task

    def update(self, raw: Raw, plan: Plan, prev: Optional[Task] = None) -> Task:
        prev = prev or self._task
        ee = self._ee(raw)
        nxt = self._update_flags_and_phase(raw, plan, prev, ee)
        nxt.reward = float(self._compute_reward(raw, plan, prev, nxt, ee))
        nxt.success, nxt.failed, nxt.hold_s = self._success_or_fail(raw, plan, nxt, ee, prev)
        self._task = nxt
        return nxt

    def _ee(self, raw: Raw) -> np.ndarray:
        if self.kin is None:
            # 테스트용: 그리퍼 링크 근사로 말단을 관절 기반이 아닌 큐브 근처로 두지 않음.
            # kinematics 없이 합성 관측을 쓸 때는 memory['ee']를 넣는다.
            if 'ee' in self._task.memory:
                return np.asarray(self._task.memory['ee'], dtype=np.float64)
            return np.zeros(3)
        return self.kin.ee_xyz(raw.q)

    def set_ee_override(self, ee: np.ndarray) -> None:
        """합성 테스트에서 FK 대신 말단 위치를 주입한다."""
        self._task.memory['ee'] = np.asarray(ee, dtype=np.float64)

    def _update_flags_and_phase(
        self, raw: Raw, plan: Plan, prev: Task, ee: np.ndarray,
    ) -> Task:
        raise NotImplementedError

    def _compute_reward(
        self, raw: Raw, plan: Plan, prev: Task, nxt: Task, ee: np.ndarray,
    ) -> float:
        raise NotImplementedError

    def _success_or_fail(
        self, raw: Raw, plan: Plan, nxt: Task, ee: np.ndarray, prev: Task,
    ) -> tuple[bool, bool, float]:
        raise NotImplementedError

    @staticmethod
    def _dist_improve(prev_d: Optional[float], cur_d: float) -> float:
        if prev_d is None:
            return 0.0
        return float(prev_d - cur_d)

    def _gripper_openness(self, q_grip: float) -> float:
        """1에 가까울수록 열림. open/closed는 memory 또는 기본값."""
        open_r = float(self._task.memory.get('open_rad', -0.7854))
        closed_r = float(self._task.memory.get('closed_rad', 0.1735))
        if abs(closed_r - open_r) < 1e-6:
            return 0.0
        # open=1, closed=0
        return float(np.clip((closed_r - q_grip) / (closed_r - open_r), 0.0, 1.0))
