#!/usr/bin/env python3
"""SB3 check_env + 같은 시드·명령열 재현성 점검.

예:
  python3 scripts/check_env.py --task pick_place
"""
from __future__ import annotations

import argparse
import sys

import numpy as np
from stable_baselines3.common.env_checker import check_env

from so_arm_rl.env import SoArmRosEnv


def reproducibility(env: SoArmRosEnv, seed: int = 0, steps: int = 5, tol: float = 0.05) -> float:
    """같은 시드·행동열을 두 번 실행해 관절·큐브 위치의 최대 차이를 반환한다."""
    rng = np.random.default_rng(0)
    actions = [rng.uniform(-0.3, 0.3, size=4).astype(np.float32) for _ in range(steps)]

    def rollout():
        obs, _ = env.reset(seed=seed)
        qs, cubes = [], []
        for a in actions:
            obs, _, term, trunc, _ = env.step(a)
            raw = env.session.ros.get_raw()
            qs.append(raw.q.copy())
            cubes.append(raw.cubes[env._plan.moving].p.copy())
            if term or trunc:
                break
        return np.asarray(qs), np.asarray(cubes)

    q1, c1 = rollout()
    q2, c2 = rollout()
    n = min(len(q1), len(q2))
    if n == 0:
        return float('inf')
    dq = float(np.max(np.abs(q1[:n] - q2[:n])))
    dc = float(np.max(np.abs(c1[:n] - c2[:n])))
    return max(dq, dc)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', choices=['pick_place', 'stack'], default='pick_place')
    parser.add_argument('--tol', type=float, default=0.05)
    args = parser.parse_args()

    env = SoArmRosEnv(task=args.task)
    env.episode_steps = 30
    try:
        print('=== SB3 check_env ===')
        check_env(env, warn=True)
        print('check_env: PASS')

        print('=== reproducibility ===')
        err = reproducibility(env, seed=0, steps=5, tol=args.tol)
        print(f'max |Δ| (q, cube) = {err:.6f} (tol={args.tol})')
        if err > args.tol:
            print('reproducibility: FAIL')
            return 1
        print('reproducibility: PASS')
        return 0
    finally:
        env.close()


if __name__ == '__main__':
    sys.exit(main())
