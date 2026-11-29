"""관측 기반 휴리스틱 정책 (검증·데모용).

obs[12:15]=cube-ee, obs[15:18]=goal-cube.
"""
from __future__ import annotations

import numpy as np


class HeuristicPolicy:
    """에피소드마다 reset() 후 action()을 호출한다."""

    def __init__(self) -> None:
        self.close_hold = 0

    def reset(self) -> None:
        self.close_hold = 0

    def action(self, obs: np.ndarray, phase: str) -> np.ndarray:
        ee_to_cube = np.asarray(obs[12:15], dtype=np.float64)
        cube_to_goal = np.asarray(obs[15:18], dtype=np.float64)
        a = np.zeros(4, dtype=np.float32)

        def _dir(v: np.ndarray, scale: float = 1.0) -> np.ndarray:
            n = float(np.linalg.norm(v)) + 1e-8
            return (np.clip(scale * v / n, -1.0, 1.0)).astype(np.float32)

        xy = float(np.linalg.norm(ee_to_cube[:2]))
        z_err = float(ee_to_cube[2])
        d = float(np.linalg.norm(ee_to_cube))
        goal_xy = float(np.linalg.norm(cube_to_goal[:2]))

        if phase == 'approach':
            self.close_hold = 0
            if xy > 0.03:
                hover = np.array([ee_to_cube[0], ee_to_cube[1], z_err + 0.05])
                a[:3] = _dir(hover)
                a[3] = -1.0
            elif z_err < -0.035:
                a[:3] = np.array([0.0, 0.0, -0.5], dtype=np.float32)
                a[3] = -1.0
            else:
                a[:3] = _dir(ee_to_cube, scale=0.2)
                a[3] = 1.0
            return a

        if phase == 'grasp':
            if d > 0.05:
                self.close_hold = 0
                a[:3] = _dir(ee_to_cube, scale=0.5)
                a[3] = 1.0
            elif self.close_hold < 8:
                # 닫은 채 잠시 유지한 뒤 상승
                self.close_hold += 1
                a[:3] = np.zeros(3, dtype=np.float32)
                a[3] = 1.0
            else:
                a[:3] = np.array([0.0, 0.0, 0.7], dtype=np.float32)
                a[3] = 1.0
            return a

        if phase in ('lift', 'carry'):
            if d > 0.08:
                a[:3] = _dir(ee_to_cube, scale=0.5)
                a[3] = 1.0
            else:
                tgt = cube_to_goal + np.array([0.0, 0.0, 0.05])
                a[:3] = _dir(tgt)
                a[3] = 1.0
            return a

        if phase == 'place':
            if goal_xy > 0.025 or float(cube_to_goal[2]) > 0.025:
                a[:3] = _dir(cube_to_goal)
                a[3] = 1.0
            else:
                a[:3] = np.array([0.0, 0.0, 0.8], dtype=np.float32)
                a[3] = -1.0
            return a

        a[:3] = _dir(ee_to_cube)
        a[3] = -1.0
        return a


_DEFAULT = HeuristicPolicy()


def heuristic_action(obs: np.ndarray, phase: str) -> np.ndarray:
    """무상태 편의 함수 (테스트용). 에피소드 간 상태 공유에 주의."""
    return _DEFAULT.action(obs, phase)
