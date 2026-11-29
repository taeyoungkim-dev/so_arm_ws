"""heuristic 정책 단위 테스트 (ROS 없음)."""
import numpy as np

from so_arm_rl.heuristic import heuristic_action


def _obs(ee_to_cube, cube_to_goal=None):
    o = np.zeros(26, dtype=np.float32)
    o[12:15] = ee_to_cube
    o[15:18] = cube_to_goal if cube_to_goal is not None else [0.1, 0, 0]
    return o


def test_approach_moves_toward_cube():
    a = heuristic_action(_obs([0.2, 0.0, -0.1]), 'approach')
    assert a.shape == (4,)
    assert a[0] > 0.3
    assert a[3] < 0


def test_approach_close_closes_gripper():
    a = heuristic_action(_obs([0.01, 0.0, -0.02]), 'approach')
    assert a[3] > 0.5


def test_grasp_closes_then_lifts():
    from so_arm_rl.heuristic import HeuristicPolicy
    p = HeuristicPolicy()
    # 처음 몇 스텝은 닫힘 유지
    a0 = p.action(_obs([0.01, 0.0, 0.01]), 'grasp')
    assert a0[3] > 0.5
    for _ in range(8):
        p.action(_obs([0.01, 0.0, 0.01]), 'grasp')
    a_lift = p.action(_obs([0.01, 0.0, 0.01]), 'grasp')
    assert a_lift[2] > 0.5 and a_lift[3] > 0.5


def test_place_opens_when_aligned():
    a = heuristic_action(_obs([0.0, 0.0, -0.1], [0.0, 0.0, 0.0]), 'place')
    assert a[3] < 0
