"""정책 행동 [dx, dy, dz, g] → 관절 목표 q_target[6].

g=-1 열림, g=+1 닫힘. joint_trajectory_bridge를 거치지 않으므로
작업 영역·관절 위치 한계를 여기서 적용한다.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

from so_arm_rl.datatypes import ARM_JOINT_NAMES, GRIPPER_JOINT, JOINT_NAMES, Raw
from so_arm_rl.kinematics import Kinematics


@dataclass
class ActionFlags:
    clipped: bool = False
    ik_fail: bool = False


@dataclass
class ActionConfig:
    max_delta_m: Tuple[float, float, float] = (0.02, 0.02, 0.02)
    workspace_min: Tuple[float, float, float] = (0.05, -0.30, 0.0)
    workspace_max: Tuple[float, float, float] = (0.40, 0.30, 0.35)
    # teleop_ik_node와 같게: 열림=한계 중점, 닫힘=upper
    open_rad: float | None = None
    closed_rad: float | None = None


class ActionMapper:
    def __init__(self, kinematics: Kinematics, config: ActionConfig | None = None):
        self.kin = kinematics
        self.cfg = config or ActionConfig()
        if self.cfg.open_rad is None or self.cfg.closed_rad is None:
            lo, hi = kinematics.gripper_limit
            self.cfg.open_rad = 0.5 * (lo + hi)
            self.cfg.closed_rad = hi

    def map(self, a: Sequence[float], raw: Raw) -> Tuple[np.ndarray, ActionFlags]:
        a = np.asarray(a, dtype=np.float64).reshape(4)
        a = np.clip(a, -1.0, 1.0)
        flags = ActionFlags()

        ee = self.kin.ee_xyz(raw.q)
        delta = a[:3] * np.asarray(self.cfg.max_delta_m, dtype=np.float64)
        target = ee + delta
        clipped = self._clip_workspace(target)
        flags.clipped = bool(np.any(np.abs(clipped - (ee + delta)) > 1e-9))
        target = clipped

        q_now = raw.q_dict()
        sol = self.kin.ik(target, q_now)
        if sol is None:
            flags.ik_fail = True
            q_target = raw.q.copy()
        else:
            q_target = np.array([sol[n] for n in ARM_JOINT_NAMES]
                                + [0.0], dtype=np.float64)

        # g: -1 → open, +1 → closed
        g = float(a[3])
        open_r, closed_r = float(self.cfg.open_rad), float(self.cfg.closed_rad)
        grip = 0.5 * (open_r + closed_r) + 0.5 * (closed_r - open_r) * g
        lo, hi = self.kin.gripper_limit
        # 한계 경계에서 컨트롤러가 예외로 비활성화되지 않도록 여유를 둔다.
        # (MuJoCo가 한계를 살짝 넘기면 CM이 so_arm_controller를 unconfigured로 내린다.)
        margin = 1.5e-2
        grip = float(np.clip(grip, lo + margin, hi - margin))
        q_target[5] = grip

        # 관절 위치 한계
        for i, name in enumerate(ARM_JOINT_NAMES):
            lim = self.kin.joint_limit(name)
            if lim is not None:
                q_lo, q_hi = lim
                before = q_target[i]
                q_target[i] = float(np.clip(q_target[i], q_lo, q_hi))
                if abs(q_target[i] - before) > 1e-9:
                    flags.clipped = True

        # ik_fail이면 그리퍼만 갱신하고 팔은 현재 자세 유지
        if flags.ik_fail:
            q_target[:5] = raw.q[:5]

        assert q_target.shape == (6,)
        assert list(JOINT_NAMES)
        return q_target, flags

    def _clip_workspace(self, xyz: np.ndarray) -> np.ndarray:
        lo = np.asarray(self.cfg.workspace_min, dtype=np.float64)
        hi = np.asarray(self.cfg.workspace_max, dtype=np.float64)
        return np.minimum(np.maximum(xyz, lo), hi)
