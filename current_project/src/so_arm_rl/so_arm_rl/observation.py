"""관측 벡터 obs float32[26] 생성."""
from __future__ import annotations

import numpy as np

from so_arm_rl.datatypes import Plan, Raw, Task
from so_arm_rl.kinematics import Kinematics

OBS_DIM = 26


class ObservationBuilder:
    def __init__(self, kinematics: Kinematics):
        self.kin = kinematics

    def build(self, raw: Raw, plan: Plan, task: Task) -> np.ndarray:
        ee = self.kin.ee_xyz(raw.q)
        cube = raw.cubes[plan.moving]
        ee_to_cube = cube.p - ee
        cube_to_goal = plan.goal_xyz - cube.p
        flags = task.flags.as_array()
        obs = np.concatenate([
            raw.q.astype(np.float32),
            raw.dq.astype(np.float32),
            ee_to_cube.astype(np.float32),
            cube_to_goal.astype(np.float32),
            cube.v.astype(np.float32),
            flags,
            np.array([task.hold_s], dtype=np.float32),
        ])
        if obs.shape != (OBS_DIM,):
            raise RuntimeError(f'obs 차원 오류: {obs.shape}')
        return obs
