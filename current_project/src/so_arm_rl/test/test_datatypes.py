"""datatypes.py 입출력 테스트 (ROS 없이)."""
import numpy as np
import pytest

from so_arm_rl.datatypes import (
    CubeState, InfraError, JOINT_NAMES, Plan, Pose, Raw, Task, TaskFlags, Tray)


def make_raw():
    cube = CubeState(p=[0.2, 0.1, 0.015], quat=[0, 0, 0, 1], v=[0, 0, 0], w=[0, 0, 0])
    return Raw(t=1.5, q=np.zeros(6), dq=np.zeros(6), cubes={'cube_red': cube})


def test_raw_shapes_and_dict():
    raw = make_raw()
    assert raw.q.shape == (6,) and raw.q.dtype == np.float64
    assert list(raw.q_dict()) == list(JOINT_NAMES)
    assert raw.cubes['cube_red'].p.shape == (3,)


def test_raw_rejects_wrong_length():
    with pytest.raises(ValueError):
        Raw(t=0.0, q=np.zeros(5), dq=np.zeros(6))
    with pytest.raises(ValueError):
        CubeState(p=[0, 0], quat=[0, 0, 0, 1], v=[0, 0, 0], w=[0, 0, 0])


def test_plan_validation():
    tray = Tray(center=[0.14, -0.24, 0], inner=[0.08, 0.08], floor_z=0.004, wall_h=0.03)
    poses = {'cube_red': Pose([0.22, 0.12, 0.015])}
    plan = Plan(poses, moving='cube_red', base=None, goal_xyz=[0.14, -0.24, 0.019], tray=tray)
    assert plan.cube_poses['cube_red'].quat.tolist() == [0, 0, 0, 1]
    with pytest.raises(ValueError):
        Plan(poses, moving='cube_green', base=None, goal_xyz=[0, 0, 0], tray=tray)
    with pytest.raises(ValueError):
        Plan(poses, moving='cube_red', base='cube_blue', goal_xyz=[0, 0, 0], tray=tray)


def test_task_defaults_and_flags():
    task = Task()
    assert task.phase == 'approach' and not task.success and task.hold_s == 0.0
    assert task.flags.as_array().tolist() == [0, 0, 0, 0]
    assert TaskFlags(grasped=True, released=True).as_array().tolist() == [1, 0, 0, 1]
    with pytest.raises(ValueError):
        Task(phase='unknown')


def test_infra_error_is_runtime_error():
    assert issubclass(InfraError, RuntimeError)
