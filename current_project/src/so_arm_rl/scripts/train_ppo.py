#!/usr/bin/env python3
"""PPO 학습.

예:
  python3 scripts/train_ppo.py --config config/ppo_pick_place.yaml --run-name smoke
"""
from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback

from so_arm_rl.env import SoArmRosEnv
from so_arm_rl.run_utils import (
    config_path, evaluate_policy, load_yaml, runs_dir, write_json,
)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default='ppo_pick_place.yaml')
    parser.add_argument('--run-name', required=True)
    parser.add_argument('--timesteps', type=int, default=None, help='설정 파일 값 덮어쓰기')
    args = parser.parse_args()

    cfg_file = Path(args.config)
    if not cfg_file.is_file():
        cfg_file = config_path(Path(args.config).name)
    cfg = load_yaml(cfg_file)
    run = runs_dir(args.run_name)
    shutil.copy(cfg_file, run / 'config.yaml')
    rl_env_name = cfg.get('rl_env', 'rl_env.yaml')
    rl_env_path = config_path(rl_env_name)
    shutil.copy(rl_env_path, run / 'rl_env.yaml')

    task = cfg['task']
    env = SoArmRosEnv(task=task, config=rl_env_path)
    if 'episode_steps' in cfg:
        env.episode_steps = int(cfg['episode_steps'])
    try:
        eval_seeds = list(cfg.get('eval_seeds', [100, 101]))
        n_base = int(cfg.get('baseline_episodes', 2))
        base_seeds = eval_seeds[:n_base]

        print('=== baseline eval (untrained) ===')
        baseline = evaluate_policy(env, None, base_seeds, deterministic=False)
        write_json(run / 'baseline_eval.json', baseline)
        print(f"baseline success {baseline['success_count']}/{baseline['success_total']}")

        ppo_kwargs = dict(cfg.get('ppo', {}))
        device = cfg.get('device', 'cpu')
        model = PPO('MlpPolicy', env, device=device, **ppo_kwargs)

        total = int(args.timesteps if args.timesteps is not None else cfg['total_timesteps'])
        ckpt_every = int(cfg.get('checkpoint_every', max(total // 2, 1)))
        ckpt_cb = CheckpointCallback(
            save_freq=max(ckpt_every, 1),
            save_path=str(run / 'checkpoints'),
            name_prefix='ppo',
        )

        t0 = time.monotonic()
        print(f'=== learn total_timesteps={total} ===')
        model.learn(total_timesteps=total, callback=ckpt_cb, progress_bar=False)
        elapsed = time.monotonic() - t0
        model.save(str(run / 'model'))
        # SB3는 model.zip 으로 저장
        steps_per_sec = total / elapsed if elapsed > 0 else 0.0
        write_json(run / 'train_summary.json', {
            'total_timesteps': total,
            'elapsed_s': elapsed,
            'steps_per_sec': steps_per_sec,
            'baseline_success': f"{baseline['success_count']}/{baseline['success_total']}",
        })
        # progress.csv 는 SB3 Monitor 없이도 요약 JSON으로 남긴다.
        print(f'saved {run / "model.zip"}  ({steps_per_sec:.2f} steps/s)')
        return 0
    finally:
        env.close()


if __name__ == '__main__':
    sys.exit(main())
