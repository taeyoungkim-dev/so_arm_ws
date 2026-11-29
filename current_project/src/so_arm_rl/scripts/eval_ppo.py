#!/usr/bin/env python3
"""체크포인트 평가.

예:
  python3 scripts/eval_ppo.py --run-name smoke --episodes 5
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from stable_baselines3 import PPO

from so_arm_rl.env import SoArmRosEnv
from so_arm_rl.run_utils import evaluate_policy, load_yaml, runs_dir, write_json


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-name', required=True)
    parser.add_argument('--episodes', type=int, default=None)
    parser.add_argument('--model', default=None, help='기본: runs/<name>/model.zip')
    args = parser.parse_args()

    run = runs_dir(args.run_name)
    cfg_path = run / 'config.yaml'
    if not cfg_path.is_file():
        print(f'config.yaml 없음: {cfg_path}', file=sys.stderr)
        return 1
    cfg = load_yaml(cfg_path)
    rl_env_path = run / 'rl_env.yaml'
    model_path = Path(args.model) if args.model else (run / 'model.zip')
    if not model_path.is_file():
        print(f'모델 없음: {model_path}', file=sys.stderr)
        return 1

    eval_seeds = list(cfg.get('eval_seeds', [100]))
    n = int(args.episodes if args.episodes is not None else cfg.get('eval_episodes', len(eval_seeds)))
    seeds = eval_seeds[:n]

    env = SoArmRosEnv(task=cfg['task'], config=rl_env_path if rl_env_path.is_file() else None)
    if 'episode_steps' in cfg:
        env.episode_steps = int(cfg['episode_steps'])
    try:
        model = PPO.load(str(model_path), device=cfg.get('device', 'cpu'))
        print(f'=== eval {model_path} episodes={len(seeds)} deterministic=True ===')
        result = evaluate_policy(env, model, seeds, deterministic=True)
        write_json(run / 'eval.json', result)
        print(f"success {result['success_count']}/{result['success_total']}")
        for row in result['episodes']:
            print(f"  seed={row['seed']} success={row['success']} "
                  f"phase={row['last_phase']} obj_err={row['obj_err']}")
        return 0
    finally:
        env.close()


if __name__ == '__main__':
    sys.exit(main())
