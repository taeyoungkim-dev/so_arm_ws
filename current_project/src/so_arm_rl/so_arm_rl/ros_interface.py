"""ROS 2 토픽 발행·구독 어댑터.

발행: /so_arm_controller/joint_trajectory (JointTrajectory, 6관절 절대 목표)
구독: /joint_states, /so_arm_controller/controller_state, /rl/cube_states, /clock
sim_manager와 하나의 rclpy Node를 공유한다.
"""
from __future__ import annotations

import threading
import time
from typing import Dict, Optional

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mujoco_ros2_control_msgs.msg import FreeJointStateArray

from so_arm_rl.datatypes import (
    CUBE_NAMES, CubeState, InfraError, JOINT_NAMES, Raw,
)

REALTIME_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class RosInterface:
    """백그라운드 executor로 토픽을 돌리는 얇은 래퍼.

    Node를 직접 만들지 않고 외부에서 받은 Node에 pub/sub를 붙인다.
    """

    def __init__(
        self,
        node: Node,
        *,
        joint_traj_topic: str = '/so_arm_controller/joint_trajectory',
        joint_states_topic: str = '/joint_states',
        controller_state_topic: str = '/so_arm_controller/controller_state',
        cube_states_topic: str = '/rl/cube_states',
        clock_topic: str = '/clock',
        observation_timeout_s: float = 2.0,
        stale_tol_s: float = 0.5,
    ):
        self.node = node
        self.observation_timeout_s = observation_timeout_s
        self.stale_tol_s = stale_tol_s
        self._lock = threading.Lock()
        self._joint: Optional[JointState] = None
        self._ctrl: Optional[JointTrajectoryControllerState] = None
        self._cubes: Optional[FreeJointStateArray] = None
        self._clock_sec = 0.0
        self._cb = ReentrantCallbackGroup()

        # so_arm_controller의 joint_trajectory 구독은 BEST_EFFORT다.
        self._pub = node.create_publisher(JointTrajectory, joint_traj_topic, REALTIME_QOS)
        node.create_subscription(
            JointState, joint_states_topic, self._on_joint, REALTIME_QOS,
            callback_group=self._cb)
        node.create_subscription(
            JointTrajectoryControllerState, controller_state_topic, self._on_ctrl,
            REALTIME_QOS, callback_group=self._cb)
        node.create_subscription(
            FreeJointStateArray, cube_states_topic, self._on_cubes, REALTIME_QOS,
            callback_group=self._cb)
        node.create_subscription(
            Clock, clock_topic, self._on_clock, REALTIME_QOS, callback_group=self._cb)

    def _on_joint(self, msg: JointState) -> None:
        with self._lock:
            self._joint = msg

    def _on_ctrl(self, msg: JointTrajectoryControllerState) -> None:
        with self._lock:
            self._ctrl = msg

    def _on_cubes(self, msg: FreeJointStateArray) -> None:
        with self._lock:
            self._cubes = msg

    def _on_clock(self, msg: Clock) -> None:
        with self._lock:
            self._clock_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

    def publish(self, q_target: np.ndarray, duration_s: float = 0.1) -> None:
        q_target = np.asarray(q_target, dtype=np.float64).reshape(6)
        if duration_s <= 0.0:
            raise ValueError('duration_s는 양수여야 합니다.')
        msg = JointTrajectory()
        msg.joint_names = list(JOINT_NAMES)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q_target]
        # velocities는 비운다. MuJoCo 위치 액추에이터 + velocity command_interface 조합은
        # 지원되지 않으며, 속도 0 명령이 위치 유지를 깨뜨린다 (control_mujoco.yaml 참고).
        sec = int(duration_s)
        nsec = int(round((duration_s - sec) * 1e9))
        if nsec >= 1_000_000_000:
            sec += 1
            nsec -= 1_000_000_000
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]
        self._pub.publish(msg)

    def get_raw(self, timeout_s: Optional[float] = None) -> Raw:
        """관절·큐브·시계가 모두 도착한 Raw를 돌려준다."""
        timeout_s = self.observation_timeout_s if timeout_s is None else timeout_s
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                joint, cubes, t = self._joint, self._cubes, self._clock_sec
            if joint is not None and cubes is not None and t > 0.0:
                return self._build_raw(joint, cubes, t)
            time.sleep(0.01)
        raise InfraError(
            f'관측 시간초과 ({timeout_s}s): joint={self._joint is not None}, '
            f'cubes={self._cubes is not None}, clock={self._clock_sec}')

    def reference_matches(self, q_target: np.ndarray, tol: float = 0.05) -> bool:
        """컨트롤러 참조 위치가 q_target과 허용 오차 안에 있는지."""
        with self._lock:
            ctrl = self._ctrl
        if ctrl is None or not ctrl.reference.positions:
            return False
        name_to_ref = {
            n: float(p) for n, p in zip(ctrl.joint_names, ctrl.reference.positions)}
        try:
            refs = np.array([name_to_ref[n] for n in JOINT_NAMES], dtype=np.float64)
        except KeyError:
            return False
        return bool(np.max(np.abs(refs - np.asarray(q_target, dtype=np.float64))) <= tol)

    def sim_time(self) -> float:
        with self._lock:
            return self._clock_sec

    def _build_raw(self, joint: JointState, cubes: FreeJointStateArray, t: float) -> Raw:
        name_to_i = {n: i for i, n in enumerate(joint.name)}
        try:
            q = np.array([joint.position[name_to_i[n]] for n in JOINT_NAMES], dtype=np.float64)
            if joint.velocity and len(joint.velocity) == len(joint.name):
                dq = np.array(
                    [joint.velocity[name_to_i[n]] for n in JOINT_NAMES], dtype=np.float64)
            else:
                dq = np.zeros(6)
        except KeyError as exc:
            raise InfraError(f'/joint_states에 필요한 관절이 없습니다: {exc}') from exc

        cube_map: Dict[str, CubeState] = {}
        for entry in cubes.free_joints:
            if entry.name not in CUBE_NAMES:
                continue
            p = entry.pose.pose.position
            o = entry.pose.pose.orientation
            v = entry.twist.twist.linear
            w = entry.twist.twist.angular
            cube_map[entry.name] = CubeState(
                p=[p.x, p.y, p.z], quat=[o.x, o.y, o.z, o.w],
                v=[v.x, v.y, v.z], w=[w.x, w.y, w.z],
            )
        missing = [n for n in CUBE_NAMES if n not in cube_map]
        if missing:
            raise InfraError(f'/rl/cube_states에 큐브가 없습니다: {missing}')

        # 시계와 큐브 시각이 stale_tol_s 이상 벌어지면 오래된 관측으로 본다.
        cube_t = cubes.header.stamp.sec + cubes.header.stamp.nanosec * 1e-9
        if cube_t > 0.0 and abs(t - cube_t) > self.stale_tol_s:
            raise InfraError(
                f'오래된 관측: clock={t:.3f}, cube_stamp={cube_t:.3f}')

        return Raw(t=t, q=q, dq=dq, cubes=cube_map)


class RosSession:
    """rclpy 초기화 + Node + MultiThreadedExecutor를 한 묶음으로 관리한다."""

    def __init__(self, node_name: str = 'so_arm_rl'):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(node_name)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._thread.start()
        self.ros = RosInterface(self.node)
        # sim_manager는 나중에 같은 node에 붙인다.

    def shutdown(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
