"""env.py 입출력 테스트 (실행 중인 rl_sim 필요)."""
import time

import numpy as np
import pytest

from so_arm_rl.env import SoArmRosEnv
from so_arm_rl.observation import OBS_DIM
from so_arm_rl.ros_interface import RosSession
from so_arm_rl.sim_manager import SimManager


@pytest.fixture(scope='module')
def env():
    session = RosSession('so_arm_rl_env_test')
    sim = SimManager(session.node)
    sim.wait_ready(timeout_s=15.0)
    # 컨트롤러 active + 관측이 올 때까지 free-running 상태일 수 있음
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        try:
            session.ros.get_raw(timeout_s=0.5)
            break
        except Exception:
            time.sleep(0.2)
    e = SoArmRosEnv(task='pick_place', session=session, own_session=False)
    yield e
    e.close()
    session.shutdown()


def test_reset_step_shapes(env):
    obs, info = env.reset(seed=0)
    assert obs.shape == (OBS_DIM,) and obs.dtype == np.float32
    assert 'phase' in info and 'obj_err' in info
    obs2, reward, terminated, truncated, info2 = env.step(np.zeros(4, dtype=np.float32))
    assert obs2.shape == (OBS_DIM,)
    assert isinstance(reward, float)
    assert isinstance(terminated, bool) and isinstance(truncated, bool)


def test_reset_seed_reproducible_plan(env):
    obs_a, info_a = env.reset(seed=0)
    # 같은 시드로 다시 리셋하면 큐브가 같은 곳으로
    raw1 = env.session.ros.get_raw()
    p1 = raw1.cubes['cube_red'].p.copy()
    env.reset(seed=0)
    raw2 = env.session.ros.get_raw()
    p2 = raw2.cubes['cube_red'].p.copy()
    assert np.linalg.norm(p1 - p2) < 0.02
