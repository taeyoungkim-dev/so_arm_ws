"""에피소드 장면 배치 (Plan) 생성.

arena.mjcf.xacro 기준 치수:
  큐브 한 변 0.03, 기본 위치 cube_red/green/blue, 트레이 중심 (0.14, -0.24)
첫 실험은 도달 가능한 고정 배치를 쓰고, 시드로 작은 오프셋만 준다.
"""
from __future__ import annotations

from typing import Dict, Iterable, Optional, Sequence, Set, Tuple

import numpy as np

from so_arm_rl.datatypes import CUBE_NAMES, Plan, Pose, Tray

CUBE_HALF = 0.015
CUBE_Z = 0.015
DEFAULT_CUBES = {
    'cube_red': np.array([0.22, 0.12, CUBE_Z]),
    'cube_green': np.array([0.20, -0.10, CUBE_Z]),
    'cube_blue': np.array([0.26, 0.0, CUBE_Z]),
}
TRAY = Tray(
    center=[0.14, -0.24, 0.0],
    inner=[0.08, 0.08],
    floor_z=0.004,
    wall_h=0.03,
)
GOAL_Z = TRAY.floor_z + CUBE_HALF  # ≈ 0.019

# 평가 시드는 학습 시드와 겹치지 않는다.
DEFAULT_TRAIN_SEEDS: Tuple[int, ...] = tuple(range(10))
DEFAULT_EVAL_SEEDS: Tuple[int, ...] = tuple(range(100, 110))


class Scene:
    def __init__(
        self,
        *,
        train_seeds: Sequence[int] = DEFAULT_TRAIN_SEEDS,
        eval_seeds: Sequence[int] = DEFAULT_EVAL_SEEDS,
        max_offset: float = 0.02,
        fixed_first: bool = True,
    ):
        self.train_seeds = set(int(s) for s in train_seeds)
        self.eval_seeds = set(int(s) for s in eval_seeds)
        overlap = self.train_seeds & self.eval_seeds
        if overlap:
            raise ValueError(f'학습·평가 시드가 겹칩니다: {sorted(overlap)}')
        self.max_offset = float(max_offset)
        self.fixed_first = bool(fixed_first)
        self.tray = TRAY

    def make_plan(self, task: str, seed: int) -> Plan:
        if task not in ('pick_place', 'stack'):
            raise ValueError(f'알 수 없는 task: {task}')
        rng = np.random.default_rng(int(seed))
        poses = self._place_cubes(rng, seed)
        if task == 'pick_place':
            moving = 'cube_red'
            base = None
            goal = np.array(
                [self.tray.center[0], self.tray.center[1], GOAL_Z], dtype=np.float64)
        else:
            moving = 'cube_red'
            base = 'cube_green'
            # 아래 큐브 위에 쌓기 목표 (한 변 높이)
            bp = poses[base].p
            goal = np.array([bp[0], bp[1], bp[2] + 2 * CUBE_HALF], dtype=np.float64)
        return Plan(
            cube_poses=poses, moving=moving, base=base, goal_xyz=goal, tray=self.tray)

    def _place_cubes(self, rng: np.random.Generator, seed: int) -> Dict[str, Pose]:
        # seed 0 등 첫 실험용 고정 배치
        if self.fixed_first and seed in (0, 100):
            return {n: Pose(p.copy()) for n, p in DEFAULT_CUBES.items()}

        for _ in range(100):
            poses = {}
            ok = True
            for name, base in DEFAULT_CUBES.items():
                offset = rng.uniform(-self.max_offset, self.max_offset, size=2)
                p = base.copy()
                p[0] += offset[0]
                p[1] += offset[1]
                poses[name] = Pose(p)
            if self._valid(poses):
                return poses
        # 실패 시 기본 배치
        return {n: Pose(p.copy()) for n, p in DEFAULT_CUBES.items()}

    def _valid(self, poses: Dict[str, Pose]) -> bool:
        names = list(poses)
        for i, a in enumerate(names):
            pa = poses[a].p
            if self._overlaps_tray(pa):
                return False
            for b in names[i + 1:]:
                if np.linalg.norm(pa[:2] - poses[b].p[:2]) < 2.2 * CUBE_HALF:
                    return False
        return True

    def _overlaps_tray(self, p: np.ndarray) -> bool:
        # 큐브 전체가 트레이 AABB와 겹치면 시작 배치로 부적합
        half = CUBE_HALF
        tx, ty = self.tray.center[0], self.tray.center[1]
        # 트레이 바깥 한 변 0.10 → half 0.05
        outer = 0.05
        return (abs(p[0] - tx) < outer + half) and (abs(p[1] - ty) < outer + half)


def assert_seed_sets_disjoint(train: Iterable[int], eval_: Iterable[int]) -> None:
    overlap = set(train) & set(eval_)
    if overlap:
        raise ValueError(f'시드 겹침: {sorted(overlap)}')
