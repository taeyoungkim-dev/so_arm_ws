"""모든 모듈이 공유하는 데이터 타입.

단위: 길이 m, 각도 rad, 시간 s. 좌표계: base_link.
- Raw : 한 시점의 관측 원본 (관절 + 큐브)
- Plan: 에피소드의 장면 배치 (큐브 시작 자세, 목표, 트레이)
- Task: 작업 진행 상태 (보상, 성공, 단계, 유지 시간)
"""
from dataclasses import dataclass, field
from typing import Dict, Optional

import numpy as np

# control.yaml의 so_arm_controller / joint_state_broadcaster 관절 순서와 같다.
JOINT_NAMES = (
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_flex_joint',
    'wrist_flex_joint',
    'wrist_roll_joint',
    'gripper_joint',
)
ARM_JOINT_NAMES = JOINT_NAMES[:5]
GRIPPER_JOINT = JOINT_NAMES[5]

CUBE_NAMES = ('cube_red', 'cube_green', 'cube_blue')
PHASES = ('approach', 'grasp', 'lift', 'carry', 'place')


class InfraError(RuntimeError):
    """통신 시간초과, 오래된 관측, 서비스 실패 같은 인프라 오류.

    정책의 실패가 아니므로 에피소드 결과가 아니라 수집 중단 사유로 다룬다.
    """


def _vec(value, n, name):
    arr = np.asarray(value, dtype=np.float64).reshape(-1)
    if arr.shape != (n,):
        raise ValueError(f'{name}: 길이 {n}이 필요하지만 {arr.shape}를 받았습니다.')
    return arr


@dataclass
class CubeState:
    """큐브 하나의 자세와 속도. quat은 (x, y, z, w)."""
    p: np.ndarray
    quat: np.ndarray
    v: np.ndarray
    w: np.ndarray

    def __post_init__(self):
        self.p = _vec(self.p, 3, 'CubeState.p')
        self.quat = _vec(self.quat, 4, 'CubeState.quat')
        self.v = _vec(self.v, 3, 'CubeState.v')
        self.w = _vec(self.w, 3, 'CubeState.w')


@dataclass
class Raw:
    """관측 원본. q, dq는 JOINT_NAMES 순서."""
    t: float
    q: np.ndarray
    dq: np.ndarray
    cubes: Dict[str, CubeState] = field(default_factory=dict)

    def __post_init__(self):
        self.t = float(self.t)
        self.q = _vec(self.q, 6, 'Raw.q')
        self.dq = _vec(self.dq, 6, 'Raw.dq')

    def q_dict(self) -> Dict[str, float]:
        return {n: float(v) for n, v in zip(JOINT_NAMES, self.q)}


@dataclass
class Pose:
    p: np.ndarray
    quat: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 1.0]))

    def __post_init__(self):
        self.p = _vec(self.p, 3, 'Pose.p')
        self.quat = _vec(self.quat, 4, 'Pose.quat')


@dataclass
class Tray:
    """트레이: center는 월드 (x, y, 0), inner는 안쪽 한 변 (x, y)."""
    center: np.ndarray
    inner: np.ndarray
    floor_z: float
    wall_h: float

    def __post_init__(self):
        self.center = _vec(self.center, 3, 'Tray.center')
        self.inner = _vec(self.inner, 2, 'Tray.inner')


@dataclass
class Plan:
    """에피소드 장면 배치. base는 쌓기의 아래 큐브(없으면 None)."""
    cube_poses: Dict[str, Pose]
    moving: str
    base: Optional[str]
    goal_xyz: np.ndarray
    tray: Tray

    def __post_init__(self):
        self.goal_xyz = _vec(self.goal_xyz, 3, 'Plan.goal_xyz')
        if self.moving not in self.cube_poses:
            raise ValueError(f'moving 큐브 {self.moving!r}가 cube_poses에 없습니다.')
        if self.base is not None and self.base not in self.cube_poses:
            raise ValueError(f'base 큐브 {self.base!r}가 cube_poses에 없습니다.')


@dataclass
class TaskFlags:
    grasped: bool = False
    lifted: bool = False
    in_goal: bool = False
    released: bool = False

    def as_array(self) -> np.ndarray:
        return np.array(
            [self.grasped, self.lifted, self.in_goal, self.released], dtype=np.float32)


@dataclass
class Task:
    """작업 진행 상태. memory는 보상 계산용 내부 기록(이전 거리 등)이다."""
    reward: float = 0.0
    success: bool = False
    failed: bool = False
    phase: str = 'approach'
    hold_s: float = 0.0
    flags: TaskFlags = field(default_factory=TaskFlags)
    memory: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.phase not in PHASES:
            raise ValueError(f'phase {self.phase!r}는 {PHASES} 중 하나여야 합니다.')
