"""시뮬레이션 서비스 클라이언트.

서비스 (전체 이름, rl_sim.launch.py 기준):
  /mujoco_ros2_control_node/set_pause
  /mujoco_ros2_control_node/step_simulation
  /mujoco_ros2_control_node/reset_world
  /controller_manager/switch_controller
"""
from __future__ import annotations

import time
from typing import Optional

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Twist, TwistStamped, Vector3
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import ResetWorld, SetPause, StepSimulation
from rclpy.node import Node
from std_msgs.msg import Header

from so_arm_rl.datatypes import InfraError, Plan


class SimManager:
    def __init__(
        self,
        node: Node,
        *,
        pause_srv: str = '/mujoco_ros2_control_node/set_pause',
        step_srv: str = '/mujoco_ros2_control_node/step_simulation',
        reset_srv: str = '/mujoco_ros2_control_node/reset_world',
        switch_srv: str = '/controller_manager/switch_controller',
        physics_steps_per_control: int = 10,
        service_timeout_s: float = 5.0,
        controller_name: str = 'so_arm_controller',
    ):
        self.node = node
        self.physics_steps_per_control = physics_steps_per_control
        self.service_timeout_s = service_timeout_s
        self.controller_name = controller_name
        self._pause = node.create_client(SetPause, pause_srv)
        self._step = node.create_client(StepSimulation, step_srv)
        self._reset = node.create_client(ResetWorld, reset_srv)
        self._switch = node.create_client(SwitchController, switch_srv)

    def wait_ready(self, timeout_s: float = 30.0) -> None:
        deadline = time.monotonic() + timeout_s
        clients = (self._pause, self._step, self._reset, self._switch)
        for client in clients:
            remaining = max(0.1, deadline - time.monotonic())
            if not client.wait_for_service(timeout_sec=remaining):
                raise InfraError(f'서비스 대기 시간초과: {client.srv_name}')

    def ensure_controller_active(self) -> None:
        """so_arm_controller가 active가 아니면 configure+activate를 시도한다."""
        from controller_manager_msgs.srv import ConfigureController, ListControllers
        list_cli = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        if not list_cli.wait_for_service(timeout_sec=5.0):
            raise InfraError('list_controllers 서비스 없음')
        fut = list_cli.call_async(ListControllers.Request())
        deadline = time.monotonic() + self.service_timeout_s
        while time.monotonic() < deadline and not fut.done():
            time.sleep(0.01)
        if not fut.done():
            raise InfraError('list_controllers 시간초과')
        states = {c.name: c.state for c in fut.result().controller}
        state = states.get(self.controller_name, '')
        if state == 'active':
            return
        # switch/configure 는 use_sim_time 이라 pause 후 pump 한다.
        self.pause(True)
        if state in ('unconfigured', 'finalized', ''):
            cfg_cli = self.node.create_client(
                ConfigureController, '/controller_manager/configure_controller')
            if not cfg_cli.wait_for_service(timeout_sec=5.0):
                raise InfraError('configure_controller 서비스 없음')
            req = ConfigureController.Request()
            req.name = self.controller_name
            resp = self._call(cfg_cli, req, pump_sim=True)
            if not resp.ok:
                raise InfraError(f'configure_controller 실패: {self.controller_name}')
        self._switch_controller(activate=[self.controller_name], deactivate=[])

    def pause(self, paused: bool = True) -> None:
        req = SetPause.Request()
        req.paused = bool(paused)
        resp = self._call(self._pause, req)
        if not resp.success:
            raise InfraError(f'set_pause 실패: {resp.message}')

    def advance(self, n_ctrl: int = 1) -> None:
        """제어 주기 n_ctrl개만큼 물리를 진행한다 (기본 1주기 = 물리 10스텝)."""
        if n_ctrl <= 0:
            raise ValueError('n_ctrl은 양수여야 합니다.')
        req = StepSimulation.Request()
        req.steps = int(n_ctrl * self.physics_steps_per_control)
        resp = self._call(self._step, req)
        if not resp.success:
            raise InfraError(f'step_simulation 실패: {resp.message}')

    def reset(self, seed: int, plan: Plan) -> bool:
        """컨트롤러 비활성 → ResetWorld(큐브 배치) → 컨트롤러 활성 → 짧은 advance."""
        del seed  # 배치는 plan에 이미 반영되어 있다. 시드 기록용 인자.
        self._switch_controller(activate=[], deactivate=[self.controller_name])
        req = ResetWorld.Request()
        req.keyframe = ''
        for name, pose in plan.cube_poses.items():
            entry = FreeJointState()
            entry.name = name
            entry.pose = PoseStamped(
                header=Header(frame_id=''),  # 월드 좌표계
                pose=Pose(
                    position=Point(x=float(pose.p[0]), y=float(pose.p[1]), z=float(pose.p[2])),
                    orientation=Quaternion(
                        x=float(pose.quat[0]), y=float(pose.quat[1]),
                        z=float(pose.quat[2]), w=float(pose.quat[3])),
                ),
            )
            entry.twist = TwistStamped(
                header=Header(frame_id=''),
                twist=Twist(
                    linear=Vector3(x=0.0, y=0.0, z=0.0),
                    angular=Vector3(x=0.0, y=0.0, z=0.0),
                ),
            )
            req.state_overrides.free_joints.append(entry)
        resp = self._call(self._reset, req)
        if not resp.success:
            raise InfraError(f'reset_world 실패: {resp.message}')
        self._switch_controller(activate=[self.controller_name], deactivate=[])
        # 컨트롤러가 새 상태를 받도록 짧게 진행
        self.advance(1)
        return True

    def _switch_controller(self, activate, deactivate) -> None:
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        # use_sim_time + pause 상태에서는 컨트롤러 매니저가 시계가 흘러야 전환을 끝낸다.
        req.timeout = Duration(sec=10, nanosec=0)
        resp = self._call(self._switch, req, pump_sim=True)
        if not resp.ok:
            raise InfraError(f'switch_controller 실패: {resp.message}')

    def _call(self, client, request, *, pump_sim: bool = False):
        fut = client.call_async(request)
        deadline = time.monotonic() + self.service_timeout_s
        while time.monotonic() < deadline:
            if fut.done():
                return fut.result()
            if pump_sim:
                # 대기 중에도 물리 1제어주기를 진행해 CM이 전환을 처리하게 한다.
                # (이미 free-running이면 step이 거절되므로 무시한다.)
                step_req = StepSimulation.Request()
                step_req.steps = int(self.physics_steps_per_control)
                step_fut = self._step.call_async(step_req)
                step_deadline = time.monotonic() + 1.0
                while not step_fut.done() and time.monotonic() < step_deadline:
                    time.sleep(0.005)
            time.sleep(0.01)
        raise InfraError(f'서비스 호출 시간초과: {client.srv_name}')
