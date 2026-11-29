"""tasks 입출력 테스트 (합성 Raw, ROS 없음)."""
import numpy as np

from so_arm_rl.datatypes import CubeState, Plan, Pose, Raw, Tray
from so_arm_rl.scene import GOAL_Z
from so_arm_rl.tasks.pick_place import PickPlaceTask
from so_arm_rl.tasks.stack import StackTask


def _tray():
    return Tray([0.14, -0.24, 0], [0.08, 0.08], 0.004, 0.03)


def _plan_pick():
    poses = {
        'cube_red': Pose([0.22, 0.12, 0.015]),
        'cube_green': Pose([0.20, -0.10, 0.015]),
        'cube_blue': Pose([0.26, 0.0, 0.015]),
    }
    return Plan(poses, 'cube_red', None, [0.14, -0.24, GOAL_Z], _tray())


def _raw(cube_p, cube_v=None, q=None, others=None):
    cubes = {
        'cube_red': CubeState(cube_p, [0, 0, 0, 1], cube_v or [0, 0, 0], [0, 0, 0]),
        'cube_green': CubeState([0.20, -0.10, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
        'cube_blue': CubeState([0.26, 0.0, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
    }
    if others:
        cubes.update(others)
    return Raw(0.0, np.asarray(q if q is not None else [0, 0, 0, 0, 0, -0.7854]), np.zeros(6), cubes)


def test_pick_place_success_sequence():
    task = PickPlaceTask(dt=0.1, thresholds={'hold_s': 0.3})
    task.reset()
    plan = _plan_pick()
    # 접근·파지
    task.set_ee_override(np.array([0.22, 0.12, 0.03]))
    t1 = task.update(_raw([0.22, 0.12, 0.015], q=[0, 0, 0, 0, 0, 0.1]), plan)
    assert t1.flags.grasped
    # 들기
    task.set_ee_override(np.array([0.22, 0.12, 0.08]))
    t2 = task.update(_raw([0.22, 0.12, 0.08], q=[0, 0, 0, 0, 0, 0.1]), plan)
    assert t2.flags.lifted and t2.memory.get('lifted_once')
    # 트레이에 놓고 손 뗌
    goal = plan.goal_xyz
    task.set_ee_override(goal + np.array([0, 0, 0.1]))
    t3 = task.update(_raw(goal, q=[0, 0, 0, 0, 0, -0.7854]), plan)
    assert t3.flags.in_goal and t3.flags.released
    # 유지
    t4 = task.update(_raw(goal, q=[0, 0, 0, 0, 0, -0.7854]), plan)
    t5 = task.update(_raw(goal, q=[0, 0, 0, 0, 0, -0.7854]), plan)
    t6 = task.update(_raw(goal, q=[0, 0, 0, 0, 0, -0.7854]), plan)
    assert t6.success
    assert t6.hold_s >= 0.3


def test_pick_place_push_not_success():
    """밀기만 하고 들지 않으면 성공이 아니다."""
    task = PickPlaceTask(dt=0.1)
    task.reset()
    plan = _plan_pick()
    goal = plan.goal_xyz
    task.set_ee_override(goal + np.array([0, 0, 0.1]))
    for _ in range(10):
        t = task.update(_raw(goal, q=[0, 0, 0, 0, 0, -0.7854]), plan)
    assert not t.success  # lifted_once 없음


def test_stack_hold_timer_resets():
    task = StackTask(dt=0.5, thresholds={'stack_hold_s': 2.0})
    task.reset()
    poses = {
        'cube_red': Pose([0.20, -0.10, 0.045]),
        'cube_green': Pose([0.20, -0.10, 0.015]),
        'cube_blue': Pose([0.26, 0.0, 0.015]),
    }
    plan = Plan(poses, 'cube_red', 'cube_green', [0.20, -0.10, 0.045], _tray())
    task.set_ee_override(np.array([0.20, -0.10, 0.15]))

    def stacked(v_top=0.0):
        return _raw(
            [0.20, -0.10, 0.045], cube_v=[0, 0, v_top],
            q=[0, 0, 0, 0, 0, -0.7854],
            others={
                'cube_green': CubeState([0.20, -0.10, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
            },
        )

    t1 = task.update(stacked(0.0), plan)
    t2 = task.update(stacked(0.0), plan)
    t3 = task.update(stacked(0.0), plan)
    assert abs(t3.hold_s - 1.5) < 1e-6
    # 무너짐 → 타이머 초기화
    t4 = task.update(stacked(0.2), plan)
    assert t4.hold_s == 0.0
    # 다시 유지 → 2초
    t5 = task.update(stacked(0.0), plan)
    t6 = task.update(stacked(0.0), plan)
    t7 = task.update(stacked(0.0), plan)
    t8 = task.update(stacked(0.0), plan)
    assert t8.success
