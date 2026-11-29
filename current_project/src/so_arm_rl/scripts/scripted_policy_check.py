#!/usr/bin/env python3
"""작업 성공·실패 판정 검증.

합성 Raw 시퀀스로 판정 로직을 검사한다. (실기동 궤적 검증은 env live 테스트에서 한다.)

예:
  python3 scripts/scripted_policy_check.py --task pick_place --scenario success
  python3 scripts/scripted_policy_check.py --task pick_place --scenario all
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from so_arm_rl.datatypes import CubeState, Plan, Pose, Raw, Tray
from so_arm_rl.scene import GOAL_Z
from so_arm_rl.tasks.pick_place import PickPlaceTask
from so_arm_rl.tasks.stack import StackTask

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / 'runs' / 'checks'


def _tray():
    return Tray([0.14, -0.24, 0], [0.08, 0.08], 0.004, 0.03)


def _plan_pick():
    poses = {
        'cube_red': Pose([0.22, 0.12, 0.015]),
        'cube_green': Pose([0.20, -0.10, 0.015]),
        'cube_blue': Pose([0.26, 0.0, 0.015]),
    }
    return Plan(poses, 'cube_red', None, [0.14, -0.24, GOAL_Z], _tray())


def _raw(p, q_grip=-0.7854, v=None):
    cubes = {
        'cube_red': CubeState(p, [0, 0, 0, 1], v or [0, 0, 0], [0, 0, 0]),
        'cube_green': CubeState([0.20, -0.10, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
        'cube_blue': CubeState([0.26, 0.0, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
    }
    return Raw(0.0, np.array([0, 0, 0, 0, 0, q_grip]), np.zeros(6), cubes)


def run_pick_place(scenario: str) -> dict:
    task = PickPlaceTask(dt=0.1, thresholds={'hold_s': 0.3})
    task.reset()
    plan = _plan_pick()
    goal = plan.goal_xyz

    if scenario == 'success':
        seq = [
            (np.array([0.22, 0.12, 0.03]), [0.22, 0.12, 0.015], 0.1),
            (np.array([0.22, 0.12, 0.08]), [0.22, 0.12, 0.08], 0.1),
            (goal + [0, 0, 0.1], list(goal), -0.7854),
            (goal + [0, 0, 0.1], list(goal), -0.7854),
            (goal + [0, 0, 0.1], list(goal), -0.7854),
            (goal + [0, 0, 0.1], list(goal), -0.7854),
        ]
        expect_success = True
    elif scenario == 'push':
        # 들지 않고 트레이로만 민다
        seq = [
            (goal + [0, 0, 0.1], list(goal), -0.7854),
        ] * 10
        expect_success = False
    elif scenario == 'drop':
        # 들었다가 트레이 밖에서 놓침
        seq = [
            (np.array([0.22, 0.12, 0.03]), [0.22, 0.12, 0.015], 0.1),
            (np.array([0.22, 0.12, 0.08]), [0.22, 0.12, 0.08], 0.1),
            (np.array([0.30, 0.20, 0.15]), [0.30, 0.20, 0.015], -0.7854),
        ] * 3
        expect_success = False
    else:
        raise ValueError(scenario)

    last = None
    for ee, p, g in seq:
        task.set_ee_override(np.asarray(ee, dtype=np.float64))
        last = task.update(_raw(p, q_grip=g), plan)
    actual = bool(last.success)
    return {
        'task': 'pick_place',
        'scenario': scenario,
        'expect_success': expect_success,
        'actual_success': actual,
        'phase': last.phase,
        'pass': actual == expect_success,
    }


def run_stack(scenario: str) -> dict:
    task = StackTask(dt=0.5, thresholds={'stack_hold_s': 2.0})
    task.reset()
    poses = {
        'cube_red': Pose([0.20, -0.10, 0.045]),
        'cube_green': Pose([0.20, -0.10, 0.015]),
        'cube_blue': Pose([0.26, 0.0, 0.015]),
    }
    plan = Plan(poses, 'cube_red', 'cube_green', [0.20, -0.10, 0.045], _tray())
    task.set_ee_override(np.array([0.20, -0.10, 0.15]))

    def stacked(v=0.0):
        return _raw([0.20, -0.10, 0.045], q_grip=-0.7854, v=[0, 0, v])

    if scenario == 'success':
        for _ in range(4):
            last = task.update(stacked(0.0), plan)
        expect = True
    elif scenario == 'collapse':
        for _ in range(2):
            last = task.update(stacked(0.0), plan)
        last = task.update(stacked(0.3), plan)  # 무너짐
        for _ in range(2):
            last = task.update(stacked(0.0), plan)
        expect = False  # 연속 2초 미달
    else:
        raise ValueError(scenario)
    return {
        'task': 'stack',
        'scenario': scenario,
        'expect_success': expect,
        'actual_success': bool(last.success),
        'phase': last.phase,
        'hold_s': last.hold_s,
        'pass': bool(last.success) == expect,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', choices=['pick_place', 'stack'], required=True)
    parser.add_argument(
        '--scenario',
        default='all',
        help='pick_place: success|push|drop|all / stack: success|collapse|all',
    )
    args = parser.parse_args()
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    if args.task == 'pick_place':
        scenarios = ['success', 'push', 'drop'] if args.scenario == 'all' else [args.scenario]
        results = [run_pick_place(s) for s in scenarios]
    else:
        scenarios = ['success', 'collapse'] if args.scenario == 'all' else [args.scenario]
        results = [run_stack(s) for s in scenarios]

    all_pass = True
    for r in results:
        status = 'PASS' if r['pass'] else 'FAIL'
        print(f"{status}  {r['task']}/{r['scenario']}: "
              f"expect={r['expect_success']} actual={r['actual_success']} phase={r['phase']}")
        path = OUT_DIR / f"{r['task']}_{r['scenario']}.json"
        path.write_text(json.dumps(r, indent=2), encoding='utf-8')
        all_pass = all_pass and r['pass']
    return 0 if all_pass else 1


if __name__ == '__main__':
    sys.exit(main())
