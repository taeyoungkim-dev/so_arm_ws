"""테스트용 URDF 생성 (xacro, ROS 패키지 share 경로 사용)."""
import subprocess
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

from so_arm_control.so_arm_utils.robot_description import urdf_xacro_cmd


@pytest.fixture(scope='session')
def so101_urdf_xml() -> str:
    """실물/시뮬레이션 공통 so101 URDF (하드웨어 타입 real, 카메라 없음)."""
    pkg_desc = get_package_share_directory('so_arm_description')
    pkg_ctrl = get_package_share_directory('so_arm_control')
    xacro = 'xacro'
    cmd = urdf_xacro_cmd(
        xacro, pkg_desc, pkg_ctrl, 'so101',
        wrist_camera_urdf='false',
    )
    # Command() 형식은 공백 구분 문자열
    result = subprocess.run(cmd.split(), capture_output=True, text=True, check=True)
    assert '<robot' in result.stdout
    return result.stdout


@pytest.fixture(scope='session')
def kinematics(so101_urdf_xml):
    from so_arm_rl.kinematics import Kinematics
    return Kinematics(so101_urdf_xml)
