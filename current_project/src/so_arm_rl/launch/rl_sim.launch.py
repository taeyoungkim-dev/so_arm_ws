#!/usr/bin/env python3
"""RL용 MuJoCo 시뮬레이터 기동 (프로세스 B).

so_arm_control/launch/control.launch.py의 mujoco 경로를 복사해 단순화한 것이다.
control.launch.py는 플러그인 YAML을 코드에 고정해 넘기고 launch 인자로 바꿀 수 없으므로,
여기서 FreeJointStatePublisherPlugin 설정 YAML(config/mujoco_free_joint_plugin.yaml)을
하나 더 넘긴다.

고정 설정: so101, mujoco, arena(큐브 3개 + 트레이), use_sim_time, 손목 카메라 없음.
시뮬레이터 창이 필요하면 mujoco_headless:=false 로 바꾼다.
기동하는 노드: robot_state_publisher, mujoco_ros2_control(ros2_control_node),
  joint_state_broadcaster·so_arm_controller 스포너, joint_trajectory_bridge.
"""
import subprocess
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from so_arm_control.so_arm_utils.robot_description import urdf_xacro_cmd

MODEL = 'so101'


def launch_setup(context):
    mujoco_headless = LaunchConfiguration('mujoco_headless').perform(context)

    pkg_desc = FindPackageShare('so_arm_description').perform(context)
    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    pkg_mujoco = FindPackageShare('so_arm_mujoco').perform(context)
    pkg_rl = FindPackageShare('so_arm_rl').perform(context)
    xacro = FindExecutable(name='xacro').perform(context)

    # MJCF는 메시 경로가 파일시스템 기준이라 디스크에 써야 한다.
    mjcf_xml = subprocess.run(
        [xacro, f'{pkg_mujoco}/mjcf/so_arm.mjcf.xacro', f'so_arm_config:={MODEL}',
         'scene:=arena', 'wrist_camera_mjcf:=false'],
        capture_output=True, text=True, check=True,
    ).stdout
    mjcf_file = tempfile.NamedTemporaryFile(
        mode='w', suffix='.xml', prefix=f'{MODEL}_mujoco_rl_', delete=False)
    mjcf_file.write(mjcf_xml)
    mjcf_file.close()

    xacro_cmd = urdf_xacro_cmd(
        xacro, pkg_desc, pkg_ctrl, MODEL, hardware_type='mujoco',
        mujoco_model=mjcf_file.name, mujoco_headless=mujoco_headless,
        wrist_camera_urdf='false',
    )
    robot_description = {
        'robot_description': ParameterValue(Command([xacro_cmd]), value_type=str)
    }

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='log',
        parameters=[robot_description, {'use_sim_time': True}],
        name='robot_state_publisher',
        arguments=['--ros-args', '--log-level', 'WARN'],
    )

    # 원본 so_arm_control 설정을 쓴다. (MuJoCo가 velocity command를 경고해도
    # 컨트롤러 활성화는 이 설정에서 정상 동작한다.)
    control_yaml = f'{pkg_ctrl}/config/control.yaml'
    # 비상정지 플러그인(기존) + 큐브 상태 플러그인(RL용)
    mujoco_plugin_params = [
        f'{pkg_mujoco}/config/mujoco_ros2_control_plugins.yaml',
        f'{pkg_rl}/config/mujoco_free_joint_plugin.yaml',
    ]

    mujoco_control_node = Node(
        package='mujoco_ros2_control',
        executable='ros2_control_node',
        parameters=[robot_description, control_yaml, *mujoco_plugin_params,
                    {'use_sim_time': True}],
        output='both',
    )

    bridge_node = Node(
        package='so_arm_control',
        executable='joint_trajectory_bridge',
        name='joint_trajectory_bridge',
        output='screen',
        parameters=[f'{pkg_ctrl}/config/joint_trajectory_bridge.yaml'],
    )

    def spawner(name):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[name, '-c', 'controller_manager', '--controller-manager-timeout', '30'],
            output='both',
        )

    return [
        robot_state_publisher_node,
        mujoco_control_node,
        # 겹친 스포너가 종료 시 멈추는 문제를 피하려고 시차를 둔다 (control.launch.py와 동일).
        TimerAction(period=2.0, actions=[spawner('joint_state_broadcaster')]),
        TimerAction(period=2.5, actions=[spawner('so_arm_controller')]),
        bridge_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mujoco_headless', default_value='true',
            description='true면 MuJoCo 뷰어 창 없이 실행 (기본). 창이 필요하면 false.'),
        OpaqueFunction(function=launch_setup),
    ])
