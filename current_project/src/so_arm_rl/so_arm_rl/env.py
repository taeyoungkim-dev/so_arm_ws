"""Gymnasium 환경 SoArmRosEnv."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Optional, SupportsFloat, Tuple

import numpy as np
import yaml
from gymnasium import Env, spaces
from std_msgs.msg import String

from so_arm_control.so_arm_utils.qos import ROBOT_DESCRIPTION_QOS

from so_arm_rl.action_mapping import ActionConfig, ActionMapper
from so_arm_rl.datatypes import InfraError
from so_arm_rl.kinematics import Kinematics
from so_arm_rl.observation import OBS_DIM, ObservationBuilder
from so_arm_rl.ros_interface import RosSession
from so_arm_rl.scene import Scene
from so_arm_rl.sim_manager import SimManager
from so_arm_rl.tasks import get_task

_PKG_ROOT = Path(__file__).resolve().parents[1]
_DEFAULT_CONFIG = _PKG_ROOT / 'config' / 'rl_env.yaml'


class SoArmRosEnv(Env):
    """ROS 2 + MuJoCo 위의 Gymnasium 환경.

    시뮬레이터(rl_sim.launch.py)가 이미 떠 있어야 한다.
    """

    metadata = {'render_modes': []}

    def __init__(
        self,
        task: str = 'pick_place',
        config: str | Path | None = None,
        *,
        session: Optional[RosSession] = None,
        own_session: bool = True,
    ):
        super().__init__()
        self.task_name = task
        self.cfg = self._load_config(config)
        self.own_session = own_session and session is None
        self.session = session or RosSession('so_arm_rl_env')
        self.sim = SimManager(
            self.session.node,
            physics_steps_per_control=int(self.cfg['physics_steps_per_control']),
            service_timeout_s=float(self.cfg['timeout_s']['service']),
        )
        self.sim.wait_ready()
        self.sim.ensure_controller_active()
        self.sim.pause(True)

        urdf = self._wait_urdf()
        self.kin = Kinematics(urdf)
        grip = self.cfg.get('gripper', {})
        open_r = grip.get('open_rad')
        closed_r = grip.get('closed_rad')
        if open_r is None or closed_r is None:
            lo, hi = self.kin.gripper_limit
            open_r = 0.5 * (lo + hi)
            closed_r = hi - 1e-3
        self.mapper = ActionMapper(
            self.kin,
            ActionConfig(
                max_delta_m=tuple(self.cfg['max_delta_m']),
                workspace_min=tuple(self.cfg['workspace']['min']),
                workspace_max=tuple(self.cfg['workspace']['max']),
                open_rad=float(open_r),
                closed_rad=float(closed_r),
            ),
        )
        self.obs_builder = ObservationBuilder(self.kin)
        self.scene = Scene(
            train_seeds=self.cfg.get('train_seeds', range(10)),
            eval_seeds=self.cfg.get('eval_seeds', range(100, 110)),
        )
        policy_hz = float(self.cfg['policy_hz'])
        self.n_ctrl = max(1, int(round(self.cfg['control_hz'] / policy_hz)))
        self.duration_s = 1.0 / policy_hz
        self.episode_steps = int(self.cfg['episode_steps'])
        self.task = get_task(
            task,
            thresholds=self.cfg.get('thresholds'),
            reward_weights=self.cfg.get('reward_weights'),
        )
        self.task.kin = self.kin
        self.task.dt = self.duration_s
        self.task._task.memory['open_rad'] = float(open_r)
        self.task._task.memory['closed_rad'] = float(closed_r)

        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(4,), dtype=np.float32)
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(OBS_DIM,), dtype=np.float32)

        self._plan = None
        self._step_count = 0
        self._obs_timeout = float(self.cfg['timeout_s']['observation'])

    @staticmethod
    def _load_config(config: str | Path | None) -> dict:
        path = Path(config) if config else _DEFAULT_CONFIG
        if not path.is_file():
            # install share 경로
            try:
                from ament_index_python.packages import get_package_share_directory
                path = Path(get_package_share_directory('so_arm_rl')) / 'config' / 'rl_env.yaml'
            except Exception:
                pass
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f)

    def _wait_urdf(self, timeout_s: float = 10.0) -> str:
        box: dict[str, Optional[str]] = {'xml': None}

        def _cb(msg: String) -> None:
            box['xml'] = msg.data

        sub = self.session.node.create_subscription(
            String, 'robot_description', _cb, ROBOT_DESCRIPTION_QOS)
        import time
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if box['xml']:
                self.session.node.destroy_subscription(sub)
                return box['xml']
            time.sleep(0.05)
        self.session.node.destroy_subscription(sub)
        raise InfraError('robot_description 수신 시간초과')

    def reset(
        self, *, seed: int | None = None, options: dict | None = None,
    ) -> Tuple[np.ndarray, dict]:
        super().reset(seed=seed)
        if seed is None:
            seed = int(self.np_random.integers(0, 1_000_000))
        self._plan = self.scene.make_plan(self.task_name, int(seed))
        self.task.reset()
        self.task._task.memory['open_rad'] = self.mapper.cfg.open_rad
        self.task._task.memory['closed_rad'] = self.mapper.cfg.closed_rad
        self.sim.ensure_controller_active()
        self.sim.reset(int(seed), self._plan)
        raw = self.session.ros.get_raw(timeout_s=self._obs_timeout)
        task_state = self.task.update(raw, self._plan)
        obs = self.obs_builder.build(raw, self._plan, task_state)
        self._step_count = 0
        info = self._info(raw, task_state, clipped=False, ik_fail=False)
        return obs, info

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, SupportsFloat, bool, bool, dict]:
        if self._plan is None:
            raise RuntimeError('reset()을 먼저 호출하세요.')
        raw = self.session.ros.get_raw(timeout_s=self._obs_timeout)
        q_target, flags = self.mapper.map(action, raw)
        # 그리퍼 한계 등으로 컨트롤러가 떨어지면 복구 후 진행
        self.sim.ensure_controller_active()
        # 매 제어 주기마다 재발행 (단발 궤적 종료 후 위치 풀림 방지)
        for _ in range(self.n_ctrl):
            self.session.ros.publish(q_target, duration_s=self.duration_s)
            self.sim.advance(1)
        raw = self.session.ros.get_raw(timeout_s=self._obs_timeout)
        task_state = self.task.update(raw, self._plan)
        obs = self.obs_builder.build(raw, self._plan, task_state)
        self._step_count += 1
        terminated = bool(task_state.success or task_state.failed)
        truncated = self._step_count >= self.episode_steps
        info = self._info(raw, task_state, clipped=flags.clipped, ik_fail=flags.ik_fail)
        return obs, float(task_state.reward), terminated, truncated, info

    def _info(self, raw, task_state, *, clipped: bool, ik_fail: bool) -> dict[str, Any]:
        cube = raw.cubes[self._plan.moving]
        return {
            'success': task_state.success,
            'phase': task_state.phase,
            'obj_err': float(np.linalg.norm(cube.p - self._plan.goal_xyz)),
            'sim_time': float(raw.t),
            'ik_fail': ik_fail,
            'clipped': clipped,
            'failed': task_state.failed,
        }

    def close(self) -> None:
        if self.own_session:
            self.session.shutdown()
