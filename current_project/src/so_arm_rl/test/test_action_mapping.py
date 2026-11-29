"""action_mapping.py 입출력 테스트 (ROS 없이)."""
import numpy as np

from so_arm_rl.action_mapping import ActionConfig, ActionMapper
from so_arm_rl.datatypes import CubeState, Raw


def _raw(q=None):
    q = np.zeros(6) if q is None else np.asarray(q, dtype=np.float64)
    cube = CubeState([0.22, 0.12, 0.015], [0, 0, 0, 1], [0, 0, 0], [0, 0, 0])
    return Raw(t=0.0, q=q, dq=np.zeros(6), cubes={'cube_red': cube})


def test_gripper_open_close(kinematics):
    mapper = ActionMapper(kinematics)
    open_r, closed_r = mapper.cfg.open_rad, mapper.cfg.closed_rad
    q_open, _ = mapper.map([-0, 0, 0, -1.0], _raw())
    q_close, _ = mapper.map([0, 0, 0, 1.0], _raw())
    # 한계 여유(margin=1.5e-2) 때문에 closed는 URDF upper보다 안쪽이다.
    assert abs(q_open[5] - open_r) < 2e-2
    assert abs(q_close[5] - closed_r) < 2e-2
    assert q_open[5] < q_close[5]
    assert q_open.shape == (6,) and q_close.shape == (6,)


def test_delta_moves_ee_in_expected_direction(kinematics):
    # 중립 말단이 workspace_max.x 근처에 있어 +x는 잘리므로 -x로 확인한다.
    mapper = ActionMapper(
        kinematics,
        ActionConfig(
            max_delta_m=(0.02, 0.02, 0.02),
            workspace_min=(0.05, -0.30, 0.0),
            workspace_max=(0.50, 0.30, 0.45),
        ),
    )
    raw = _raw()
    ee0 = kinematics.ee_xyz(raw.q)
    q_t, flags = mapper.map([-1.0, 0.0, 0.0, -1.0], raw)
    assert not flags.ik_fail
    ee1 = kinematics.ee_xyz(q_t)
    assert ee0[0] - ee1[0] > 0.01


def test_workspace_clip(kinematics):
    # 작업 영역을 현재 말단 바로 앞에 좁게 잡아 클리핑을 강제한다.
    ee = kinematics.ee_xyz(np.zeros(6))
    cfg = ActionConfig(
        max_delta_m=(0.05, 0.05, 0.05),
        workspace_min=(ee[0] - 0.005, ee[1] - 0.005, ee[2] - 0.005),
        workspace_max=(ee[0] + 0.005, ee[1] + 0.005, ee[2] + 0.005),
    )
    mapper = ActionMapper(kinematics, cfg)
    _, flags = mapper.map([1.0, 1.0, 1.0, -1.0], _raw())
    assert flags.clipped


def test_ik_fail_keeps_arm_pose(kinematics):
    mapper = ActionMapper(
        kinematics,
        ActionConfig(
            max_delta_m=(5.0, 5.0, 5.0),  # 한 스텝에 멀리 보내 IK 실패 유도
            workspace_min=(-10, -10, -10),
            workspace_max=(10, 10, 10),
        ),
    )
    raw = _raw(q=[0.1, -0.2, 0.3, 0.0, 0.0, 0.0])
    q_t, flags = mapper.map([1.0, 1.0, 1.0, 0.0], raw)
    assert flags.ik_fail
    np.testing.assert_allclose(q_t[:5], raw.q[:5])
