#!/usr/bin/env python3
import numpy as np

from so_arm_rl.env import SoArmRosEnv
from so_arm_rl.heuristic import HeuristicPolicy


def main() -> None:
    env = SoArmRosEnv(task='pick_place', config='config/rl_env.yaml')
    env.episode_steps = 250
    policy = HeuristicPolicy()
    obs, info = env.reset(seed=1)
    policy.reset()
    phase = info['phase']
    print('start', phase, 'd', float(np.linalg.norm(obs[12:15])))
    prev_phase = phase
    for i in range(250):
        a = policy.action(obs, phase)
        obs, r, term, trunc, info = env.step(a)
        phase = info['phase']
        changed = phase != prev_phase
        if i % 10 == 0 or changed or term or trunc:
            d = float(np.linalg.norm(obs[12:15]))
            xy = float(np.linalg.norm(obs[12:14]))
            print(
                f'i={i:3d} phase={phase:8s} d={d:.3f} xy={xy:.3f} '
                f'z={float(obs[14]):.3f} g={float(a[3]):+.1f} '
                f'success={info["success"]} ik={info["ik_fail"]} '
                f'obj_err={float(info["obj_err"]):.3f}'
            )
        prev_phase = phase
        if term or trunc:
            break
    print('done success=', info['success'], 'phase=', phase)
    env.close()


if __name__ == '__main__':
    main()
