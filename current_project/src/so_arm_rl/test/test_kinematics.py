"""kinematics.py 입출력 테스트 (시뮬레이터 없이 URDF만 사용)."""
import numpy as np

from so_arm_rl.datatypes import ARM_JOINT_NAMES, JOINT_NAMES


def test_ee_xyz_at_neutral(kinematics):
    q = {n: 0.0 for n in JOINT_NAMES}
    xyz = kinematics.ee_xyz(q)
    assert xyz.shape == (3,)
    # so101 중립 자세 말단은 베이스 앞쪽 도달 영역 안
    assert 0.05 < xyz[0] < 0.45
    assert abs(xyz[1]) < 0.25
    assert 0.0 < xyz[2] < 0.45


def test_ee_xyz_array_matches_dict(kinematics):
    q_arr = np.zeros(6)
    q_dict = {n: 0.0 for n in JOINT_NAMES}
    np.testing.assert_allclose(kinematics.ee_xyz(q_arr), kinematics.ee_xyz(q_dict), atol=1e-9)


def test_ik_roundtrip(kinematics):
    q0 = {n: 0.0 for n in JOINT_NAMES}
    # 현재 말단에서 조금 이동한 목표
    target = kinematics.ee_xyz(q0) + np.array([0.02, 0.0, 0.01])
    sol = kinematics.ik(target, q0)
    assert sol is not None
    assert set(sol) == set(ARM_JOINT_NAMES)
    reached = kinematics.ee_xyz({**q0, **sol})
    assert np.linalg.norm(reached - target) < 5e-3  # 2mm 수렴 + 여유


def test_ik_unreachable_returns_none(kinematics):
    q0 = {n: 0.0 for n in JOINT_NAMES}
    sol = kinematics.ik([2.0, 2.0, 2.0], q0)  # 명백히 도달 불가
    assert sol is None


def test_gripper_limit(kinematics):
    lo, hi = kinematics.gripper_limit
    assert lo < hi
    assert abs(lo - (-1.74533)) < 1e-3
    assert abs(hi - 0.174533) < 1e-3
