#!/usr/bin/env python3
"""휴리스틱으로 pick_place/stack 성공률을 측정한다.

예:
  python3 scripts/run_heuristic.py --task pick_place --episodes 5 --seeds 0,1,2,3,4
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from so_arm_rl.env import SoArmRosEnv
from so_arm_rl.heuristic import HeuristicPolicy
from so_arm_rl.run_utils import runs_dir, write_json


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', default='pick_place')
    parser.add_argument('--episodes', type=int, default=5)
    parser.add_argument('--seeds', default=None, help='쉼표 구분. 없으면 0..N-1')
    parser.add_argument('--episode-steps', type=int, default=200)
    parser.add_argument('--run-name', default='heuristic_pick_place')
    args = parser.parse_args()

    if args.seeds:
        seeds = [int(x) for x in args.seeds.split(',')]
    else:
        seeds = list(range(args.episodes))
    seeds = seeds[: args.episodes]

    env = SoArmRosEnv(task=args.task, config='config/rl_env.yaml')
    env.episode_steps = int(args.episode_steps)
    policy = HeuristicPolicy()
    rows = []
    try:
        for seed in seeds:
            obs, info = env.reset(seed=seed)
            policy.reset()
            ep_r = 0.0
            last_phase = info.get('phase', 'approach')
            for _ in range(env.episode_steps):
                a = policy.action(obs, last_phase)
                obs, r, term, trunc, info = env.step(a)
                ep_r += float(r)
                last_phase = info.get('phase', last_phase)
                if term or trunc:
                    break
            row = {
                'seed': seed,
                'success': bool(info.get('success')),
                'last_phase': last_phase,
                'obj_err': float(info.get('obj_err', -1)),
                'ep_reward': ep_r,
                'steps': _ + 1,
            }
            rows.append(row)
            print(
                f"seed={seed} success={row['success']} "
                f"phase={row['last_phase']} steps={row['steps']} "
                f"obj_err={row['obj_err']:.3f}"
            )
    finally:
        env.close()

    out = {
        'task': args.task,
        'success_count': sum(1 for r in rows if r['success']),
        'success_total': len(rows),
        'episodes': rows,
    }
    run = runs_dir(args.run_name)
    write_json(run / 'heuristic_eval.json', out)
    print(f"success {out['success_count']}/{out['success_total']} → {run / 'heuristic_eval.json'}")
    return 0 if out['success_count'] > 0 else 1


if __name__ == '__main__':
    sys.exit(main())
