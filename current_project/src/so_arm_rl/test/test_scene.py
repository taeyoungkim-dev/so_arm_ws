"""scene.py 입출력 테스트."""
import numpy as np
import pytest

from so_arm_rl.scene import (
    DEFAULT_EVAL_SEEDS, DEFAULT_TRAIN_SEEDS, Scene, assert_seed_sets_disjoint)


def test_seed_sets_disjoint():
    assert_seed_sets_disjoint(DEFAULT_TRAIN_SEEDS, DEFAULT_EVAL_SEEDS)
    with pytest.raises(ValueError):
        Scene(train_seeds=[1, 2], eval_seeds=[2, 3])


def test_same_seed_same_plan():
    scene = Scene()
    a = scene.make_plan('pick_place', 3)
    b = scene.make_plan('pick_place', 3)
    for name in a.cube_poses:
        np.testing.assert_allclose(a.cube_poses[name].p, b.cube_poses[name].p)
    np.testing.assert_allclose(a.goal_xyz, b.goal_xyz)
    assert a.moving == 'cube_red' and a.base is None


def test_fixed_seed_zero_matches_defaults():
    scene = Scene()
    plan = scene.make_plan('pick_place', 0)
    np.testing.assert_allclose(plan.cube_poses['cube_red'].p, [0.22, 0.12, 0.015])
    np.testing.assert_allclose(plan.goal_xyz[:2], plan.tray.center[:2])


def test_no_overlap_with_tray_or_cubes():
    scene = Scene(fixed_first=False, max_offset=0.03)
    for seed in range(20):
        plan = scene.make_plan('pick_place', seed)
        assert scene._valid(plan.cube_poses)


def test_stack_plan_has_base():
    plan = Scene().make_plan('stack', 0)
    assert plan.base == 'cube_green'
    assert plan.moving == 'cube_red'
