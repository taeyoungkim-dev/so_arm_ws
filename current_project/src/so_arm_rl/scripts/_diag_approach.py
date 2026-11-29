#!/usr/bin/env python3
"""수동으로 큐브 방향 행동을 넣어 접근이 되는지 확인."""
from __future__ import annotations

import numpy as np

from so_arm_rl.env import SoArmRosEnv


def main() -> None:
    env = SoArmRosEnv(task='pick_place', config='config/rl_env.yaml')
    env.episode_steps = 40
    obs, info = env.reset(seed=0)
    ee_to_cube0 = obs[12:15].copy()
    print('reset phase', info['phase'], 'obj_err', round(info['obj_err'], 4))
    print('ee_to_cube0', ee_to_cube0, 'norm', float(np.linalg.norm(ee_to_cube0)))

    ik_fails = 0
    for i in range(30):
        d = obs[12:15]
        n = float(np.linalg.norm(d)) + 1e-8
        a = np.zeros(4, dtype=np.float32)
        a[:3] = np.clip(d / n, -1.0, 1.0)
        a[3] = -1.0
        obs, r, term, trunc, info = env.step(a)
        if info.get('ik_fail'):
            ik_fails += 1
        if i % 5 == 0 or i == 29:
            dist = float(np.linalg.norm(obs[12:15]))
            print(
                f'i={i} d={dist:.4f} r={float(r):.4f} '
                f'phase={info["phase"]} ik={info["ik_fail"]} clip={info["clipped"]}'
            )
        if term or trunc:
            break
    print('ik_fails', ik_fails, 'final_d', float(np.linalg.norm(obs[12:15])))
    env.close()


if __name__ == '__main__':
    main()
