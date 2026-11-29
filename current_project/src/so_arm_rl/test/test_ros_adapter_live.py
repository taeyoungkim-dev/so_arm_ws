"""ros_interface.py / sim_manager.py 입출력 테스트 (실행 중인 rl_sim 필요).

실행: 컨트롤러가 active인 시뮬레이터 위에서
  python -m pytest -q test/test_ros_adapter_live.py
"""
import time

import numpy as np
import pytest

from so_arm_rl.datatypes import CUBE_NAMES, JOINT_NAMES, Plan, Pose, Tray
from so_arm_rl.ros_interface import RosSession
from so_arm_rl.sim_manager import SimManager


@pytest.fixture(scope='module')
def session():
    s = RosSession('so_arm_rl_test')
    sim = SimManager(s.node)
    sim.wait_ready(timeout_s=15.0)
    # 컨트롤러가 이미 active인지 확인하고, 난 뒤에만 pause한다.
    # (pause 중에 spawner가 돌면 활성화가 타임아웃난다.)
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        try:
            raw = s.ros.get_raw(timeout_s=1.0)
            if raw is not None:
                break
        except Exception:
            time.sleep(0.2)
    else:
        # 한 번도 못 받았으면 아직 free-running일 수 있으니 그냥 진행
        pass
    sim.ensure_controller_active()
    sim.pause(True)
    sim.advance(2)
    time.sleep(0.1)
    s.ros.get_raw(timeout_s=5.0)
    s.sim = sim
    yield s
    s.shutdown()


def test_get_raw_shapes(session):
    raw = session.ros.get_raw(timeout_s=5.0)
    assert raw.q.shape == (6,) and raw.dq.shape == (6,)
    assert set(raw.cubes) == set(CUBE_NAMES)
    assert raw.t > 0.0
    assert list(raw.q_dict()) == list(JOINT_NAMES)


def test_advance_moves_clock(session):
    t0 = session.ros.sim_time()
    session.sim.advance(1)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if session.ros.sim_time() > t0 + 0.015:
            break
        time.sleep(0.01)
    assert session.ros.sim_time() > t0 + 0.015


def test_publish_moves_joint(session):
    raw0 = session.ros.get_raw(timeout_s=5.0)
    q_goal = raw0.q.copy()
    q_goal[0] = float(np.clip(raw0.q[0] + 0.2, -1.0, 1.0))
    # 매 제어 주기마다 같은 목표를 재발행한다 (단발 궤적은 종료 후 위치가 풀린다).
    for _ in range(25):
        session.ros.publish(q_goal, duration_s=0.1)
        session.sim.advance(1)
        time.sleep(0.005)
    raw1 = session.ros.get_raw(timeout_s=5.0)
    assert abs(raw1.q[0] - q_goal[0]) < 0.12, (raw0.q[0], raw1.q[0], q_goal[0])
    assert abs(raw1.q[0] - raw0.q[0]) > 0.05


def test_reset_world_places_cube(session):
    tray = Tray(center=[0.14, -0.24, 0], inner=[0.08, 0.08], floor_z=0.004, wall_h=0.03)
    target = np.array([0.25, 0.05, 0.015])
    poses = {
        'cube_red': Pose(target),
        'cube_green': Pose([0.20, -0.10, 0.015]),
        'cube_blue': Pose([0.26, 0.0, 0.015]),
    }
    plan = Plan(poses, moving='cube_red', base=None, goal_xyz=[0.14, -0.24, 0.019], tray=tray)
    assert session.sim.reset(seed=0, plan=plan)
    raw = session.ros.get_raw(timeout_s=5.0)
    err = np.linalg.norm(raw.cubes['cube_red'].p - target)
    assert err < 0.02, (raw.cubes['cube_red'].p, target, err)
