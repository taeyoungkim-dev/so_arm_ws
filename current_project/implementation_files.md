# 구현 범위와 파일 목록

[시스템 아키텍처 그림](./sys_architecture.png)의 구성 요소 중 **직접 구현할 것**, **재사용할 것**, **범위 밖**을 구분하고, 구현할 것을 파일 단위로 정리한다. 각 파일의 입출력 규격은 4장에 있다. 설계 근거는 [current_enviroment.md](./current_enviroment.md), 목표는 [current_goal.md](./current_goal.md)다.

모든 파일은 `current_project/` 안에 만든다. RL 코드는 호스트의 `current_project/src/so_arm_rl/`에 두며 컨테이너에서는 `/ros2_ws/src/so_arm_rl/`로 보인다.

## 1. 기존 아키텍처 그림에서 구현하는 영역

![sys_architecture.png 위에 구현 영역(A~I)을 표시한 그림](./sys_architecture_scope.png)

노란색 영역 A~I가 직접 구현하는 부분이다. 표시하지 않은 박스는 재사용하거나 범위 밖이다. 이 그림은 `sys_architecture.png`에 표시를 얹은 것이며 원본은 바꾸지 않는다.

| ID | 그림의 구성 요소 | 구분 | 구현할 파일 |
|---|---|---|---|
| A | 호스트 `current_project/src` | **구현** | 3장의 `so_arm_rl/` 전체가 이 안에 놓인다. |
| B | `/ros2_ws` 오버레이 colcon 빌드 | **구현** | `package.xml`, `setup.py`, `setup.cfg`, `resource/so_arm_rl` |
| C | 프로세스 A: SB3 PPO (행동 4개 `dx, dy, dz, g`) | 라이브러리 재사용, **호출 코드 구현** | `scripts/train_ppo.py`, `eval_ppo.py`, `check_env.py`, `scripted_policy_check.py`, `config/ppo_*.yaml` |
| D | 프로세스 A: Gymnasium 작업 환경 (`reset/step`, 관측, 보상, 성공 판정) | **구현** | `env.py`, `observation.py`, `scene.py`, `datatypes.py`, `tasks/*.py`, `config/rl_env.yaml` |
| E | 프로세스 A: ROS 2 어댑터 (rclpy, Pinocchio IK/FK, 토픽 발행, 시각 동기화)와 그 아래 화살표의 토픽·서비스 인터페이스 | **구현** (Pinocchio IK 계산은 재사용) | `ros_interface.py`, `sim_manager.py`, `kinematics.py`, `action_mapping.py` |
| G | 프로세스 B: 시뮬레이터 기동 (ros2 launch) | **구현** | `launch/rl_sim.launch.py` |
| H | `FreeJointStatePublisherPlugin` | 플러그인 재사용, **로드 설정 구현** | `config/mujoco_free_joint_plugin.yaml` |
| I | 컨테이너 → 호스트의 체크포인트·성공 횟수 보관 | **구현** | `train_ppo.py`, `eval_ppo.py`가 `runs/<실험 이름>/`에 기록 |
| — | `/underlay_ws`, `so_arm_controller`, `joint_state_broadcaster`, `mujoco_ros2_control` | 재사용 | 수정하지 않는다. |
| — | 기존 LeRobot 환경, SO-ARM-101 실물·카메라 | 범위 밖 | 없음 |

## 2. 구현 부분의 시스템 아키텍처

![직접 구현하는 부분의 시스템 아키텍처](./impl_architecture.png)

노란 박스가 이 저장소에서 구현하는 파일이고, 회색 박스는 재사용하는 ROS 노드다. 박스의 알파벳은 1장 그림의 영역 ID와 같다. 박스 안의 `IN`/`OUT`은 4장의 규격을 줄여 쓴 것이다.

**호출 방향**은 다음과 같다.

1. `train_ppo.py`가 `env.py`에 `a[4]`를 넣고 `obs, reward, terminated, truncated, info`를 받는다.
2. `env.py`는 `scene.py`, `observation.py`, `tasks/`를 호출한다. 이 셋은 ROS를 모르고 `Raw`·`Plan`·`Task`만 다룬다.
3. 행동은 `action_mapping.py`(→ `kinematics.py`)에서 관절 목표로 바뀐다. `env.py`가 `ros_interface.py`로 발행한다.
4. `sim_manager.py`와 `ros_interface.py`는 하나의 rclpy 노드를 공유한다. 서비스는 `sim_manager.py`, 토픽은 `ros_interface.py`가 맡는다.
5. 시뮬레이터 쪽 노드는 `rl_sim.launch.py`가 띄우고, 큐브 상태 플러그인은 `mujoco_free_joint_plugin.yaml`로 설정한다.

## 3. 파일 단위 구현 목록

```text
current_project/
├── diagrams/                       # 그림 생성 스크립트 (ROS 패키지 아님)
│   ├── make_scope_image.py         #   sys_architecture_scope.png 생성
│   └── make_impl_architecture.py   #   impl_architecture.png 생성
└── src/so_arm_rl/
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    ├── resource/so_arm_rl
    ├── launch/rl_sim.launch.py
    ├── config/
    │   ├── mujoco_free_joint_plugin.yaml
    │   ├── rl_env.yaml
    │   ├── ppo_pick_place.yaml
    │   └── ppo_stack.yaml
    ├── so_arm_rl/
    │   ├── __init__.py
    │   ├── datatypes.py
    │   ├── ros_interface.py
    │   ├── sim_manager.py
    │   ├── kinematics.py
    │   ├── action_mapping.py
    │   ├── observation.py
    │   ├── scene.py
    │   ├── env.py
    │   └── tasks/
    │       ├── __init__.py
    │       ├── base.py
    │       ├── pick_place.py
    │       └── stack.py
    ├── scripts/
    │   ├── scripted_policy_check.py
    │   ├── check_env.py
    │   ├── train_ppo.py
    │   └── eval_ppo.py
    ├── test/
    │   ├── test_action_mapping.py
    │   ├── test_tasks.py
    │   └── test_scene.py
    └── runs/                       # 실행 산출물. 코드가 아니며 git에서 제외
```

`diagrams/`의 두 스크립트는 이미 작성되어 있다. 아키텍처를 바꾸면 `current_project/`에서 `python3 diagrams/make_scope_image.py`, `python3 diagrams/make_impl_architecture.py`로 그림을 다시 만든다. `src/so_arm_rl/` 아래 파일은 아직 만들지 않았다.

## 4. 파일별 입출력 규격

### 4.1 공용 데이터 타입 (`so_arm_rl/datatypes.py`)

모든 모듈이 이 정의를 import한다. 단위는 m, rad, s다. 좌표계는 `base_link`를 기준으로 한다.

| 타입 | 필드 |
|---|---|
| `Raw` (관측 원본) | `t`: float, 시뮬레이션 시각(`/clock`). `q`: float[6] 관절각, `dq`: float[6] 관절 속도. 순서는 `shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper`(각 `_joint`). `cubes`: `{이름: {p: float[3], quat: float[4] (x,y,z,w), v: float[3], w: float[3]}}` |
| `Plan` (장면 배치) | `cube_poses`: `{이름: {p: float[3], quat: float[4]}}`. `moving`: 옮길 큐브 이름. `base`: 쌓기의 아래 큐브 이름(없으면 `None`). `goal_xyz`: float[3]. `tray`: `{center: float[3], inner: float[2], floor_z: float, wall_h: float}` |
| `Task` (작업 진행 상태) | `reward`: float. `success`: bool. `failed`: bool (복구 불가 실패). `phase`: `approach · grasp · lift · carry · place` 중 하나. `hold_s`: float, 성공 조건을 유지한 시간. `flags`: `{grasped, lifted, in_goal, released}` bool 4개 |

### 4.2 어댑터 (E)

| 파일 | 입력 | 출력 |
|---|---|---|
| `ros_interface.py` | 호출: `publish(q_target: float[6], duration_s: float)`, `get_raw(timeout_s) → Raw`. 구독: `/joint_states` (`sensor_msgs/JointState`), `/so_arm_controller/controller_state` (`control_msgs/JointTrajectoryControllerState`), `/rl/cube_states` (`mujoco_ros2_control_msgs/FreeJointStateArray`), `/clock` (`rosgraph_msgs/Clock`) | 반환: `Raw`. 같은 시뮬레이션 구간의 관절·큐브 관측을 짝지어 돌려주고, 시간초과나 오래된 관측은 `InfraError`를 던진다. 발행: `/so_arm_controller/joint_trajectory` (`trajectory_msgs/JointTrajectory`). 관절 6개 이름과 점 1개(`positions=q_target`, 양수 `time_from_start=duration_s`)를 담는다. `reference_matches(q_target, tol) → bool`로 컨트롤러 참조가 새 명령과 일치하는지 확인한다. |
| `sim_manager.py` | 호출: `pause()`, `advance(n_ctrl: int)`, `reset(seed: int, plan: Plan)` | 반환: `advance`는 진행 후 `t_sim`, `reset`은 `ok: bool`. 서비스(전체 이름은 기동 후 `ros2 service list -t`로 확인): `~/set_pause`(`SetPause`), `~/step_simulation`(`StepSimulation`, `steps = n_ctrl × physics_steps_per_control`), `~/reset_world`(`ResetWorld`, `state_overrides.free_joints = plan.cube_poses`). 컨트롤러 전환: `controller_manager_msgs`의 `SwitchController`. `reset`은 `so_arm_controller` 비활성화 → `ResetWorld` → 활성화 → 짧은 `advance` 순서다. |
| `kinematics.py` | `q: {관절 이름: rad}`, 목표 `xyz: float[3]`. URDF는 `/robot_description` 토픽에서 한 번 읽는다. | `ee_xyz(q) → float[3]` (`end_effector_link`의 FK). `ik(xyz, q_now) → {관절 이름: rad} \| None` (`_PinocchioIK.solve`). 위치 허용 오차 2 mm 안에서 수렴하지 못하면 `None`이다. |
| `action_mapping.py` | `a`: float32[4] ∈ [-1, 1], `raw: Raw` | `q_target`: float[6] (rad), `flags`: `{clipped: bool, ik_fail: bool}`. 변환: `xyz_target = ee_xyz(raw.q) + a[:3] × max_delta_m`을 작업 영역으로 자른 뒤 `ik`로 5관절 목표를 구한다. `g`는 `-1 → open_rad`, `+1 → closed_rad`로 선형 매핑해 그리퍼 목표로 쓴다. 관절 위치·속도 한계를 적용한다. `ik`가 `None`이면 `q_target = raw.q`(현재 자세 유지)이고 `ik_fail = True`다. |

### 4.3 환경 코어 (D)

| 파일 | 입력 | 출력 |
|---|---|---|
| `datatypes.py` | — | 4.1의 `Raw`, `Plan`, `Task` 정의와 `InfraError` 예외 |
| `scene.py` | `make_plan(task: str, seed: int) → Plan` | `Plan`. 시드가 같으면 같은 배치다. 큐브끼리, 큐브와 트레이가 겹치는 배치는 배제한다. 평가 시드 집합은 학습 시드 집합과 겹치지 않는다. |
| `observation.py` | `build(raw: Raw, plan: Plan, task: Task) → obs` | `obs`: float32[26]. 구성은 `q[6]`, `dq[6]`, 말단→옮길 큐브 `[3]`, 옮길 큐브→목표 `[3]`, 큐브 선속도 `[3]`, `flags` 4개, `hold_s` 1개이다. 거리 m, 각도 rad, 속도 m/s·rad/s의 스케일은 학습과 평가에 같다. |
| `tasks/base.py` | `update(raw: Raw, plan: Plan, prev: Task) → Task` | `Task`. 단계(`phase`)와 `flags`를 갱신하고, 보상 계산에 쓰는 거리 개선량과 1회성 보너스 이력을 관리한다. `reset()`으로 초기화한다. |
| `tasks/pick_place.py` | `base.py`와 같음 | `reward`: 말단–큐브 거리 감소 + 파지 후 들어 올림 + 큐브–목표 거리 감소 + 놓기 보너스. `success`: 들어 올린 이력이 있고, 큐브 전체가 트레이 안쪽 바닥에 있고, 그리퍼가 열려 물러난 뒤 낮은 속도로 정지 |
| `tasks/stack.py` | `base.py`와 같음 | `reward`: 위 큐브의 수평 중심 정렬과 높이 오차 감소 + 안정적 놓기 보너스. `success`: 아래 큐브가 바닥에 있고, 중심·높이·기울기가 지지 관계와 일치하고, 그리퍼가 떨어져 있고, 두 큐브 속도가 작은 상태가 `hold_s ≥ 2.0` 연속. 조건이 깨지면 `hold_s = 0` |
| `tasks/__init__.py` | `get_task(name: str)` | 작업 이름(`pick_place`, `stack`)에 해당하는 작업 객체 |
| `env.py` | `SoArmRosEnv(task: str, config: str)`. `reset(seed) → (obs, info)`, `step(a: float32[4])` | `step`은 `(obs: float32[26], reward: float, terminated: bool, truncated: bool, info: dict)`를 반환한다. `terminated`는 성공 또는 복구 불가 실패, `truncated`는 에피소드 제한 시간이다. `info`는 `success`, `phase`, `obj_err`(물체 위치 오차, m), `sim_time`, `ik_fail`, `clipped`를 담는다. 통신 시간초과와 오래된 관측은 `InfraError`로 알리고 수집을 중단한다. 행동 공간은 `Box(-1, 1, (4,), float32)`이다. |

### 4.4 시뮬레이터 기동 (G, H)

| 파일 | 입력 | 출력 |
|---|---|---|
| `launch/rl_sim.launch.py` | launch 인자 없음(기본값 고정: `ros2_control_hardware_type=mujoco`, `mujoco_arena=true`, `mujoco_headless=true`, `use_sim_time=true`) | 프로세스 B의 노드 기동: `robot_state_publisher`, MuJoCo 컨트롤러 노드(`mujoco_ros2_control`), 컨트롤러 스포너, `joint_trajectory_bridge`. 플러그인 YAML은 기존 두 개에 `mujoco_free_joint_plugin.yaml`을 더해 넘긴다. |
| `config/mujoco_free_joint_plugin.yaml` | — | 파라미터: `mujoco_plugins.<이름>.type = mujoco_ros2_control_plugins/FreeJointStatePublisherPlugin`, `body_names = [cube_red, cube_green, cube_blue]`, `frame_id = base_link`, 토픽 `/rl/cube_states`. 토픽 파라미터 이름은 기동 후 `ros2 param list`로 확인한다. |

### 4.5 설정

| 파일 | 입력 | 출력(키) |
|---|---|---|
| `config/rl_env.yaml` | — | `policy_hz: 10`, `control_hz: 50`, `physics_steps_per_control: 10`, `max_delta_m: [x, y, z]`, `workspace: {min: [3], max: [3]}`, `gripper: {open_rad, closed_rad}`, `timeout_s: {service, observation}`, `episode_steps` |
| `config/ppo_pick_place.yaml`, `config/ppo_stack.yaml` | — | `task`, `ppo: {learning_rate, n_steps, batch_size, …}`, `reward_weights`, `train_seeds`, `eval_seeds`(학습 시드와 분리), `total_timesteps`, `checkpoint_every` |

### 4.6 학습·평가·검증 스크립트 (C, I)

모두 컨테이너 안에서 venv의 Python으로 실행한다. 시뮬레이터(`rl_sim.launch.py`)가 먼저 떠 있어야 한다.

| 파일 | 입력 | 출력 |
|---|---|---|
| `scripts/train_ppo.py` | `--config config/ppo_*.yaml --run-name <이름>` (환경 설정은 `config/rl_env.yaml`) | `runs/<이름>/`: `config.yaml`(설정·시드 사본), `baseline_eval.json`(학습 전 정책의 평가), `progress.csv`(보상·성공률·초당 환경 스텝), `model.zip`, `checkpoints/` |
| `scripts/eval_ppo.py` | `--run-name <이름> --episodes 10` (`config.yaml`의 `eval_seeds` 사용) | `runs/<이름>/eval.json`: 시도별 `{seed, success, last_phase, obj_err}`와 `성공 횟수/전체 시도`. `deterministic=True`로 평가한다. |
| `scripts/scripted_policy_check.py` | `--task pick_place --scenario success\|push\|drop`, `--task stack --scenario success\|collapse` | 시나리오별 기대 판정과 실제 판정의 표를 출력하고 `runs/checks/<작업>_<시나리오>.json`에 저장한다. 하나라도 기대와 다르면 종료 코드 1이다. |
| `scripts/check_env.py` | `--task pick_place\|stack` | SB3 `check_env` 통과 여부와, 같은 시드·명령열을 두 번 실행한 관절·물체 상태의 최대 차이(허용 오차 이내면 PASS)를 출력한다. 실패하면 종료 코드 1이다. |

### 4.7 패키지 뼈대 (B)와 테스트

| 파일 | 입력 | 출력 |
|---|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/so_arm_rl` | `src/so_arm_rl` 소스. 의존성은 `rclpy`, `trajectory_msgs`, `sensor_msgs`, `geometry_msgs`, `control_msgs`, `builtin_interfaces`, `rosgraph_msgs`, `controller_manager_msgs`, `mujoco_ros2_control_msgs`, `so_arm_control`, `launch`, `launch_ros`, `ament_index_python` | `colcon build --symlink-install` 후 `ros2 launch so_arm_rl rl_sim.launch.py`와 `import so_arm_rl`이 동작한다. `config/`, `launch/`를 설치한다. `scripts/`는 설치하지 않고 `python3 /ros2_ws/src/so_arm_rl/scripts/<파일>`로 직접 실행한다. |
| `test/test_action_mapping.py` | 합성 `Raw`와 행동 | 이동량·작업 영역 한도, 그리퍼 매핑, `ik_fail` 처리 검증 (ROS 없이) |
| `test/test_tasks.py` | 합성 `Raw`·`Plan` 시퀀스 | 성공 판정, `hold_s` 2초 유지와 초기화 검증 |
| `test/test_scene.py` | 시드 | 같은 시드의 같은 배치, 겹침·충돌 배제, 학습·평가 시드 분리 검증 |

## 5. 구현 순서

마감(2026-11-29) 기준 순서다.

1. 패키지 뼈대(`package.xml`, `setup.py`, `setup.cfg`, `resource/so_arm_rl`), `datatypes.py`.
2. `launch/rl_sim.launch.py`, `config/mujoco_free_joint_plugin.yaml`: 큐브 상태 토픽이 나오는지 확인한다.
3. `ros_interface.py`, `sim_manager.py`, `kinematics.py`, `action_mapping.py`, `test/test_action_mapping.py`: 명령 토픽 왕복과 `ResetWorld` 큐브 배치를 확인한다.
4. `scene.py`, `observation.py`, `tasks/base.py`, `tasks/pick_place.py`, `env.py`, `scripts/scripted_policy_check.py`, `test/test_scene.py`, `test/test_tasks.py`: 성공·실패 판정을 검증한다.
5. `config/rl_env.yaml`, `config/ppo_pick_place.yaml`, `scripts/check_env.py`, `scripts/train_ppo.py`, `scripts/eval_ppo.py`: Pick-and-place PPO를 학습하고 평가한다.
6. 시간이 남으면 `tasks/stack.py`, `config/ppo_stack.yaml`로 쌓기를 추가한다.
