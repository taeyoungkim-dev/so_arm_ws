"""Pinocchio FK/IK 래퍼.

so_arm_control.so_arm_utils.kinematics._PinocchioIK 를 감싼다.
말단 링크: end_effector_link. 팔 5관절만 IK에 넣고, 그리퍼는 별도 매핑한다.
"""
from __future__ import annotations

from typing import Dict, Optional, Sequence, Tuple

import numpy as np

# pinocchio ABI 고정을 위해 so_arm_control의 kinematics를 먼저 import한다.
from so_arm_control.so_arm_utils.kinematics import _PinocchioIK  # noqa: E402

from so_arm_rl.datatypes import ARM_JOINT_NAMES, GRIPPER_JOINT, JOINT_NAMES


class Kinematics:
    """URDF XML로 FK/IK를 제공한다. 생성 후 재사용한다."""

    def __init__(
        self,
        urdf_xml: str,
        *,
        tip_link: str = 'end_effector_link',
        arm_joints: Sequence[str] = ARM_JOINT_NAMES,
        default_orientation: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        self.arm_joints = tuple(arm_joints)
        self.tip_link = tip_link
        self._ik = _PinocchioIK(
            urdf_xml, list(self.arm_joints), tip_link, default_orientation)
        # 그리퍼 한계는 URDF에서 직접 읽는다 (IK 모델에 gripper가 없을 수 있음).
        self.gripper_limit = self._parse_gripper_limit(urdf_xml)

    @staticmethod
    def _parse_gripper_limit(urdf_xml: str) -> Tuple[float, float]:
        import xml.etree.ElementTree as ET
        root = ET.fromstring(urdf_xml)
        for joint in root.findall('joint'):
            if joint.get('name') != GRIPPER_JOINT:
                continue
            lim = joint.find('limit')
            if lim is None:
                break
            return float(lim.get('lower')), float(lim.get('upper'))
        raise RuntimeError(f'{GRIPPER_JOINT} 한계를 URDF에서 찾지 못했습니다.')

    def ee_xyz(self, q: Dict[str, float] | np.ndarray) -> np.ndarray:
        """말단 위치 float[3]. q는 이름→rad dict 또는 JOINT_NAMES 순서 float[6]."""
        q_dict = self._as_dict(q)
        pos = self._ik.fk_position({n: q_dict[n] for n in self.arm_joints})
        if pos is None:
            raise RuntimeError(f'{self.tip_link} FK 실패')
        return np.asarray(pos, dtype=np.float64)

    def ik(
        self,
        xyz: Sequence[float],
        q_now: Dict[str, float] | np.ndarray,
        *,
        target_roll: Optional[float] = None,
    ) -> Optional[Dict[str, float]]:
        """목표 xyz에 대한 팔 5관절 해. 실패하면 None.

        target_roll이 None이면 현재 wrist_roll을 쓴다.
        """
        q_dict = self._as_dict(q_now)
        roll = float(q_dict[self.arm_joints[-1]] if target_roll is None else target_roll)
        current = {n: q_dict[n] for n in self.arm_joints}
        return self._ik.solve(tuple(float(v) for v in xyz), current, roll)

    def joint_limit(self, joint_name: str) -> Optional[Tuple[float, float]]:
        if joint_name == GRIPPER_JOINT:
            return self.gripper_limit
        return self._ik.joint_limit(joint_name)

    @staticmethod
    def _as_dict(q: Dict[str, float] | np.ndarray) -> Dict[str, float]:
        if isinstance(q, dict):
            return {k: float(v) for k, v in q.items()}
        arr = np.asarray(q, dtype=np.float64).reshape(-1)
        if arr.shape != (6,):
            raise ValueError(f'q 배열 길이는 6이어야 합니다: {arr.shape}')
        return {n: float(v) for n, v in zip(JOINT_NAMES, arr)}
