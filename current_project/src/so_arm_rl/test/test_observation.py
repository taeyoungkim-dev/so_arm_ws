"""observation.py 입출력 테스트."""
import numpy as np

from so_arm_rl.datatypes import CubeState, Plan, Pose, Raw, Task, Tray
from so_arm_rl.observation import OBS_DIM, ObservationBuilder
from so_arm_rl.scene import GOAL_Z


def _plan():
    tray = Tray([0.14, -0.24, 0], [0.08, 0.08], 0.004, 0.03)
    poses = {
        'cube_red': Pose([0.22, 0.12, 0.015]),
        'cube_green': Pose([0.20, -0.10, 0.015]),
        'cube_blue': Pose([0.26, 0.0, 0.015]),
    }
    return Plan(poses, 'cube_red', None, [0.14, -0.24, GOAL_Z], tray)


def test_obs_shape_and_slices(kinematics):
    builder = ObservationBuilder(kinematics)
    cube = CubeState([0.22, 0.12, 0.015], [0, 0, 0, 1], [0.1, 0, 0], [0, 0, 0])
    raw = Raw(0.0, np.zeros(6), np.zeros(6), {
        'cube_red': cube,
        'cube_green': CubeState([0.2, -0.1, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
        'cube_blue': CubeState([0.26, 0, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0]),
    })
    task = Task()
    obs = builder.build(raw, _plan(), task)
    assert obs.shape == (OBS_DIM,) and obs.dtype == np.float32
    # layout: q0-5, dq6-11, ee_to_cube12-14, cube_to_goal15-17, v18-20, flags21-24, hold25
    np.testing.assert_allclose(obs[18:21], [0.1, 0, 0])
    assert obs[25] == 0.0
    ee = kinematics.ee_xyz(raw.q)
    np.testing.assert_allclose(obs[12:15], (cube.p - ee).astype(np.float32), atol=1e-5)
