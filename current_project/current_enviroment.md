# SO-ARM-101의 PPO 시뮬레이션 환경 설계

[현재 프로젝트 목표](./current_goal.md)의 두 작업을 MuJoCo에서 학습·평가한다. **PPO는 말단의 XYZ 이동량과 그리퍼 개폐 명령을 출력한다. 시뮬레이션 팔과 그리퍼에 전달되는 모든 동작 명령은 ROS 2 토픽으로 보낸다.** Gymnasium은 Python에서 학습 루프를 관리하고, `ros2_control`과 MuJoCo는 별도의 ROS 프로세스에서 로봇을 구동한다. 실물 ACT는 시연 수집부터 추론까지 기존 LeRobot 환경이 전담한다. 이 저장소의 구현 대상은 ROS 2 기반 PPO다. [기존 개발 환경](./environment.md)

## 1. 시스템 아키텍처

```mermaid
flowchart TD
    P["SB3 PPO 학습 또는 체크포인트 평가"] -->|"행동 4개"| E["Gymnasium 작업 환경"]
    E -->|"말단 목표와 그리퍼 개폐"| K["Pinocchio IK 및 명령 변환"]
    K -->|"ROS 2 JointTrajectory 토픽"| C["so_arm_controller"]
    C --> M["MuJoCo의 SO-101과 큐브·트레이"]
    E -->|"리셋·시간 진행 서비스"| M
    M -->|"관절·물체 상태와 시뮬레이션 시각"| E
    E -->|"관측·보상·종료·성공 여부"| P
```

| 구성 | 재사용할 것 | 프로젝트에서 구현·설정할 것 |
|---|---|---|
| 물리 세계 | Jazzy 컨테이너의 `so_arm_description`, `so_arm_mujoco`, `so_arm_control`, `mujoco_ros2_control`. `arena`에는 한 변 3 cm인 자유 큐브 3개와 고정 트레이가 있다. | 같은 월드에서 작업별 물체와 목표를 지정한다. 첫 실험은 도달 가능한 고정 배치로 시작하고, 이후 시드로 시작 위치를 바꾼다. |
| 명령·관측 | 기본 모드의 6관절 `so_arm_controller`, `/joint_states`, Pinocchio FK/IK와 관절 제한. | Python 어댑터가 IK, 토픽 발행, 시뮬레이션 시각에 맞춘 관측 수집을 담당한다. 기존 `control.launch.py`는 플러그인 YAML 두 개를 코드에 고정해 넘기고 이를 바꾸는 launch 인자가 없다. 그래서 이 launch를 복사한 `rl_sim.launch.py`에서 큐브 관측용 플러그인 YAML을 하나 더 넘긴다. |
| 환경·학습 | Gymnasium `Env`, SB3 `PPO("MlpPolicy", …)`. | 호스트 `current_project/src`에 RL용 `ament_python` 패키지 `so_arm_rl`을 둔다(컨테이너의 `/ros2_ws/src`로 연결). 파일 단위 목록은 [implementation_files.md](./implementation_files.md)에 정리한다. 공통 `reset/step`, 두 작업의 보상·성공 판정, 학습·평가 진입점을 구현한다. 첫 버전은 한 시뮬레이터에 한 환경을 연결하고 작업별로 체크포인트를 저장한다. |

기존 `SoArmEnv`는 Python에서 관절 목표를 MuJoCo에 직접 쓰고 보상 0을 반환한다. 관측 구성과 모델을 참고하고, 이번 PPO 실행은 위 그림의 ROS 토픽 경로로 통일한다. `/so_arm_controller/follow_joint_trajectory`는 기존 액션 서버다. 이번에 사용할 **토픽**은 `/so_arm_controller/joint_trajectory`다. [기존 Gymnasium 구현](https://github.com/adityakamath/so_arm_ros2/blob/ccc4d40d2ced09711c871b2ff35f61978835be57/so_arm_mujoco/so_arm_mujoco/mujoco_env.py) · [컨트롤러 설정](https://github.com/adityakamath/so_arm_ros2/blob/ccc4d40d2ced09711c871b2ff35f61978835be57/so_arm_control/config/control.yaml) · [Jazzy 컨트롤러 인터페이스](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)

## 2. PPO의 행동 공간과 선택 근거

| 공개 연구·구현 | 실제 조작 행동 |
|---|---|
| Meta-World+ | MuJoCo 탁상 조작에서 말단 XYZ 변위와 그리퍼를 합친 4차원 행동을 쓴다. 논문 부록은 이 환경에서 PPO로 작업 성공률을 검증한다. [논문](https://papers.nips.cc/paper_files/paper/2025/file/da295a7037612bb3bfc1334a6f8fc8bd-Paper-Datasets_and_Benchmarks_Track.pdf) · [공식 행동 공간](https://metaworld.farama.org/benchmark/action_space/) |
| Isaac Gym의 Franka 큐브 쌓기 | 공개 PPO 예제의 기본값은 말단 위치·회전 변화와 그리퍼를 쓰는 작업공간 제어(OSC)다. SO-101에는 이 중 위치 변화와 그리퍼를 적용한다. [PPO 예제](https://github.com/isaac-sim/IsaacGymEnvs/blob/main/docs/rl_examples.md) · [기본 설정](https://github.com/isaac-sim/IsaacGymEnvs/blob/main/isaacgymenvs/cfg/task/FrankaCubeStack.yaml) |
| ManiSkill의 PickCube | 상태 기반 PPO 예제의 기본 제어 모드는 관절 위치 변화량(`pd_joint_delta_pos`)이다. [학습 코드](https://github.com/mani-skill/ManiSkill/blob/main/examples/baselines/ppo/ppo.py) |

이 사례들은 탁상 조작 PPO에 두 방식이 모두 쓰인다는 근거다. **이번에는 Meta-World의 4차원 구성을 채택한다.** 트레이와 아래 큐브를 목표로 삼는 두 작업에서 같은 행동이 같은 공간 이동을 뜻하고, SO-101용 Pinocchio IK도 재사용할 수 있다. 표의 사례만으로 분야 전체의 사용 비율을 추정하기는 어렵다.

- **정책 출력**은 `Box(-1, 1, (4,), float32)`의 `[dx, dy, dz, g]`다. 앞의 세 값에 축별 이동 한도(m/결정 스텝)를 곱해 로봇 베이스 좌표계의 **현재 측정 말단 위치**에 더한다. `g=-1`은 열림, `g=+1`은 닫힘으로 정의하고 그 사이 값을 SO-101 모델의 그리퍼 관절 목표(rad)로 선형 매핑한다.
- **관절 목표 생성**은 현재 관절각에서 시작하는 IK가 담당한다. 처음에는 큐브 방향을 고정하고 위에서 집기 쉬운 손목 자세를 선호값으로 둔다. 위치를 우선하는 기존 IK로 실제 도달 가능한 작업 영역을 확인한다. 작업 영역·관절 위치·속도 한계를 적용하고 IK가 해를 주지 못하면 현재 자세 유지 명령도 같은 토픽으로 발행해 횟수를 기록한다. [SO-101 FK/IK 구현](https://github.com/adityakamath/so_arm_ros2/blob/ccc4d40d2ced09711c871b2ff35f61978835be57/so_arm_control/so_arm_control/so_arm_utils/kinematics.py)

## 3. ROS 2 인터페이스와 한 스텝의 경계

루트 네임스페이스 한 개를 기준으로 한다. 플러그인의 출력 토픽과 시뮬레이션 서비스의 전체 이름은 launch 네임스페이스에 따라 달라질 수 있어, 시작할 때 타입과 함께 확인한다.

| 방향 | 인터페이스 | 용도 |
|---|---|---|
| 환경 → 로봇 | `/so_arm_controller/joint_trajectory` · `trajectory_msgs/msg/JointTrajectory` | IK로 구한 팔 5관절과 그리퍼 1관절의 절대 목표(rad)를 이름과 함께 한 메시지로 발행한다. 각 점에 양수 `time_from_start`를 둔다. 학습·평가·스크립트 동작이 이 토픽을 공유하며 RL 어댑터가 **직접 발행**한다. 기존 launch가 띄우는 `joint_trajectory_bridge`(입력 `joint_commands`(JointState), 출력은 같은 토픽)는 입력이 없으면 발행하지 않으므로 충돌하지 않는다. 대신 bridge의 자기충돌 검사와 가속도 제한을 거치지 않으므로, 작업 영역·관절 위치·속도 한계는 어댑터가 적용한다. 실행 중 `joint_commands`에는 아무도 발행하지 않는다. |
| 로봇 → 환경 | `/joint_states` · `sensor_msgs/msg/JointState`, `/so_arm_controller/controller_state` · `control_msgs/msg/JointTrajectoryControllerState` | `name`을 기준으로 관절 위치·속도를 정렬한다. FK로 말단 위치를 계산하고 컨트롤러의 참조와 피드백으로 명령 반영을 확인한다. |
| 물체 → 환경 | `mujoco_ros2_control_plugins/FreeJointStatePublisherPlugin` · `mujoco_ros2_control_msgs/msg/FreeJointStateArray` | 플러그인을 `rl_sim.launch.py`에서 명시적으로 로드하고 큐브 이름(`body_names`)과 좌표계(`frame_id`)를 지정한다. 설치된 플러그인 라이브러리에서 `body_names`와 `frame_id`를 확인했다. `frame_id`는 MuJoCo 바디 이름이며 비우면 월드 좌표계이고, 없는 이름이면 월드로 대체된다. 토픽 파라미터 이름은 기동 후 `ros2 param list`로 확인한다. 큐브 자세·속도는 이 토픽, 고정 트레이의 위치·안쪽 크기는 arena 모델에서 읽어 같은 좌표계로 맞춘다. |
| 시계·세계 관리 | `/clock` · `rosgraph_msgs/msg/Clock`. 시뮬레이터의 `~/set_pause`, `~/reset_world`, `~/step_simulation` | 일시정지, 에피소드 초기화, 물리 스텝 진행에 사용한다. 서비스 타입은 각각 `mujoco_ros2_control_msgs/srv/SetPause`, `ResetWorld`, `StepSimulation`이다. `ResetWorld`는 `state_overrides.free_joints`로 리셋과 동시에 큐브 위치를 지정할 수 있고, 같은 필드를 가진 `SetFreeJointState`도 설치되어 있다. |

**제어 주기 초깃값**은 정책 10 Hz(100 ms), 저장소 컨트롤러 설정은 50 Hz, 참조 MJCF의 물리 간격은 2 ms다. 이 설정이면 정책 행동 하나당 제어 5주기, 물리 50스텝이다. 실제 이미지의 주기와 처리량을 첫 실행에서 기록한다. [MuJoCo 모델](https://github.com/adityakamath/so_arm_ros2/blob/ccc4d40d2ced09711c871b2ff35f61978835be57/so_arm_mujoco/mjcf/so_arm.mjcf.xacro)

1. **초기화**. 컨트롤러 활성 상태와 구독 연결을 확인하고 시뮬레이션을 일시정지한다. `reset(seed)`는 이전 명령이 되살아나지 않도록 동작 컨트롤러를 비활성화하고, `ResetWorld`를 호출해 월드 초기화와 시드별 큐브 배치(`state_overrides.free_joints`)를 한 번에 처리한 뒤 다시 활성화한다. 전환 완료에 제어 틱이 필요하면 물리를 짧게 진행한다. 새 에피소드의 관측을 받은 뒤 버퍼, 단계 기록, 성공 유지 시간을 초기화한다.
2. **명령 발행과 물리 진행**. `step(a)`가 현재 관측으로 만든 목표를 토픽에 한 번 발행한다. 궤적 토픽에는 수락 응답이 없으므로 첫 제어 주기부터 컨트롤러 참조가 새 궤적과 일치하는지 확인한다. 물리는 정지 상태에서 제어 주기 단위로 진행하며, 실제로 경과한 시뮬레이션 시간과 같은 구간의 관절·큐브 관측을 짝짓는다. 물리 서비스의 성공 응답만으로 컨트롤러 적용이나 관측 수신을 판정할 수 없다.
3. **전이 반환**. 새 상태로 `(obs, reward, terminated, truncated, info)`를 만든다. 성공 또는 명시한 복구 불가 실패는 `terminated`, 에피소드 제한 시간은 `truncated`다. 통신 시간초과·오래된 관측은 인프라 오류로 기록하고 해당 수집을 중단한다. `info`에는 성공 여부, 마지막 도달 단계, 물체 위치 오차, 시뮬레이션 시각을 남긴다.

같은 시드·명령열을 두 번 실행해 관절·물체 상태가 허용 오차 안에 드는지 점검한다. 정지 중에는 통신 대기 제한을 단조 증가하는 실제 시간으로 측정한다. [시뮬레이션 서비스 및 리셋 주의사항](https://control.ros.org/jazzy/doc/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.html) · [자유 물체 상태 플러그인](https://control.ros.org/jazzy/doc/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.html) · [Gymnasium API](https://gymnasium.farama.org/api/env/)

## 4. 관측·보상·성공 판정

정책은 고정 길이 `float32` 벡터를 입력받는다. 팔·그리퍼 관절각과 각속도, 말단에서 옮길 큐브까지의 벡터, 옮길 큐브에서 목표까지의 벡터를 포함한다. 목표는 트레이 안쪽에 놓인 큐브의 중심 또는 아래 큐브 위에 쌓인 위 큐브의 중심이다. 큐브 속도와 그리퍼를 놓은 뒤 안정적으로 유지한 시간도 관측에 포함한다. 거리(m), 관절각(rad), 선속도(m/s), 각속도(rad/s)는 학습과 평가에 같은 스케일을 쓴다.

| 작업 | PPO가 진행을 배울 신호 | 에피소드 성공 판정 |
|---|---|---|
| Pick-and-place | 말단–큐브 거리 감소, 파지 후 들어 올림, 들어 올린 큐브–목표 거리 감소, 놓기 성공 보너스 | 실제로 들어 올린 이력이 있고, 트레이 바닥에 큐브가 지지되며 큐브 전체가 안쪽에 있다. 그리퍼가 열려 물러난 뒤 낮은 속도로 정지한다. |
| 큐브 쌓기 | 들어 올린 상단 큐브의 수평 중심 정렬과 높이 오차 감소, 안정적 놓기 보너스 | 아래 큐브는 바닥에 있고 중심·높이·기울기가 두 큐브의 지지 관계와 일치한다. 그리퍼가 떨어져 있고 두 큐브의 속도가 작은 상태가 **연속 2초** 유지된다. 조건이 깨지면 타이머를 초기화한다. |

접근·들기처럼 여러 번 왕복할 수 있는 동작에는 거리의 개선량이나 1회성 단계 보너스를 쓴다. 이력을 쓰는 단계 플래그는 관측에도 반영한다. 거리·속도 허용치와 보상 가중치는 큐브 크기, 수동 성공 궤적, 밀기·떨어뜨리기·쌓자마자 무너지기 반례로 조정한다. 학습 보상과 과제 성공률은 별도 지표로 기록한다.

**arena 치수**는 `arena.mjcf.xacro` 기준이다(월드 좌표, m). 큐브는 `cube_red`(0.22, 0.12), `cube_green`(0.20, -0.10), `cube_blue`(0.26, 0.0)이며 한 변 0.03, 시작 높이(중심) 0.015다. 트레이는 중심 (0.14, -0.24)에 바닥판 윗면 높이 0.004, 벽 윗면 높이 0.03, 벽 바깥 한 변 0.10, 안쪽 한 변 0.08이다. 큐브가 트레이 바닥에 놓이면 중심 높이는 약 0.019다. 쌓기는 위 큐브와 아래 큐브로 이 세 큐브 중 두 개를 쓴다. [arena 물체와 트레이 치수](https://github.com/adityakamath/so_arm_ros2/blob/ccc4d40d2ced09711c871b2ff35f61978835be57/so_arm_mujoco/mjcf/scenes/arena.mjcf.xacro)

## 5. 필요한 의존성

| 설치 위치·상태 | 패키지 | 이 설계에서의 역할 |
|---|---|---|
| 기존 Docker 이미지 | Ubuntu 24.04, ROS 2 Jazzy, `ros2_control`, `ros2_controllers`, `joint_trajectory_controller`, `joint_state_broadcaster` | 컨트롤러 실행과 상태 발행. 실제 설치·활성 버전은 컨테이너에서 조회한다. |
| 기존 MuJoCo 구성 | `ros-jazzy-mujoco-ros2-control`, `ros-jazzy-mujoco-ros2-control-plugins`, `mujoco_ros2_control_msgs`, `so_arm_mujoco`, `so_arm_description`, `so_arm_control`, `mujoco_ros2_plugins` | 시뮬레이터, 모델, 메시지·서비스, 관측 플러그인. 기존 launch가 로드하는 비상정지 플러그인 설정과 함께 자유 물체 플러그인 설정을 `rl_sim.launch.py`에서 넘긴다. |
| 기존 기구학·Python 기반 | `ros-jazzy-pinocchio`(Python 모듈 `pinocchio`), `xacro`, NumPy, `mujoco`, `gymnasium` | FK/IK, 모델 전개, 벡터 계산과 환경 API. 상위 프로젝트 요구사항은 `mujoco>=3.0`, `gymnasium>=1.0`이다. `glfw`는 뷰어 사용 시 활용한다. |
| 신규 Overlay에 선언 | `ament_python`, `launch`, `launch_ros`, `ament_index_python`, `rclpy`, `trajectory_msgs`, `sensor_msgs`, `geometry_msgs`, `control_msgs`, `builtin_interfaces`, `rosgraph_msgs`, `controller_manager_msgs`, `mujoco_ros2_control_msgs`, `so_arm_control` | 패키지 빌드·실행, 명령·관측, 시뮬레이션 시각, 컨트롤러 전환과 월드 관리. |
| PPO 환경에 추가 | `stable-baselines3`, 호환되는 `torch` | PPO, 상태 벡터용 MLP, 모델 저장과 평가. 첫 단일 환경은 CPU로 실행해 환경 처리량을 측정한다. 기본 CSV 기록은 SB3로 가능하며 TensorBoard는 선택 사항이다. |
| 별도 실물 IL 환경 | 기존 LeRobot, SO-101용 Feetech 지원, OpenCV 카메라 백엔드, CUDA 지원 PyTorch | LeRobot이 단독으로 실물 시연·학습·추론을 담당한다. 이 의존성은 실물 환경에 둔다. [기존 LeRobot 실행 기록](https://github.com/taeyoungkim-dev/so_arm_project/blob/main/command_summary.md) |

프로젝트 Dockerfile은 외부 저장소를 빌드 시점의 기본 브랜치에서 가져오고, 클론한 커밋을 이미지 안의 `/underlay_ws/UNDERLAY_COMMITS.txt`에 기록한다. SB3·PyTorch는 ROS 시스템 Python과 호환되는 가상환경 `/home/ubuntu/.venvs/soarm-ppo`(`--system-site-packages`)에 Dockerfile 8단계에서 설치하며, 빌드 마지막에 `rclpy`, `pinocchio`, `gymnasium`, `mujoco`, `torch`, `stable_baselines3`를 같은 인터프리터에서 import해 호환성을 확인한다. 실험 시작 시 이미지 ID, 위 커밋 파일, 아래 버전 표를 함께 기록한다. 실물 ACT는 별도 환경의 CUDA용 PyTorch를 사용한다. [Dockerfile](./Dockerfile) · [Compose의 마운트·GPU 설정](./compose.yaml) · [SB3 PPO](https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html)

**실제 설치 확인 결과**(컨테이너 `so_arm_jazzy_ppo`):

| 항목 | 확인 값 |
|---|---|
| underlay 커밋 | `so_arm_ros2` `ccc4d40d`, `sts_hardware_interface` `5dccb9d4`, `mujoco_ros2_plugins` `00ba9565` |
| venv Python·패키지 | Python 3.12.3, NumPy 1.26.4, Gymnasium 1.4.0, `mujoco` 4.0.1, torch 2.15.0+cpu, stable-baselines3 2.9.2. `pip check` 통과 |
| ROS 패키지 | `ros-jazzy-ros2-control` 4.50.0, `ros-jazzy-mujoco-ros2-control` 0.1.4, `ros-jazzy-pinocchio` 4.1.0 |
| `mujoco_ros2_control_msgs` | `srv`: `ResetWorld`, `SetFreeJointState`, `SetPause`, `StepSimulation`, `ApplyExternalWrench`. `msg`: `FreeJointState`, `FreeJointStateArray`, `SimulationState`, `ExternalWrench(Array)` |
| 플러그인 클래스 | `mujoco_ros2_control_plugins/FreeJointStatePublisherPlugin` 등 설치 확인 |

실행 시 주의할 점은 다음과 같다.
- venv 활성화는 `~/.bashrc`에 등록되어 있어 **대화형 셸에서만** 적용된다. `docker exec`로 비대화형 명령을 실행할 때는 `/home/ubuntu/.venvs/soarm-ppo/bin/python`을 직접 지정한다.
- venv의 `mujoco` 파이썬 패키지는 ROS가 설치한 시뮬레이터(`mujoco_vendor`)와 별개다. RL 어댑터는 모델 치수를 읽는 용도 외에는 `mujoco` 파이썬 API로 물리를 직접 진행하지 않고 ROS 서비스만 사용한다.
- 호스트에서 `colcon build`한 오버레이의 파이썬 스크립트 shebang은 venv가 활성화된 셸에서 venv의 Python을 가리킬 수 있다. 같은 컨테이너 안에서만 실행한다.

## 6. 구현 및 검증 순서

1. **기본 월드 확인**. 아래 명령으로 기존 시뮬레이터를 띄운다. 컨테이너 내에서 `/opt/ros/jazzy/setup.bash`와 `/underlay_ws/install/setup.bash`를 로드한다. 아래는 기존 패키지 점검용이다. 큐브 상태 토픽은 `rl_sim.launch.py`에서 플러그인을 추가한 후 나타난다. 이 launch는 `joint_trajectory_bridge`도 함께 띄우는데, 입력(`joint_commands`)이 없는 동안 발행하지 않는다.

   ```bash
   ros2 launch so_arm_control control.launch.py \
     ros2_control_hardware_type:=mujoco mujoco_arena:=true \
     mujoco_headless:=true use_sim_time:=true
   ```

   실행 중 다른 컨테이너 터미널에서 확인한다.

   ```bash
   ros2 control list_controllers
   ros2 topic info -v /so_arm_controller/joint_trajectory
   ros2 topic list -t
   ros2 service list -t
   ros2 interface show mujoco_ros2_control_msgs/srv/StepSimulation
   git -C /underlay_ws/src/so_arm_ros2 rev-parse HEAD
   ```

2. **관측과 명령 왕복 확인**. `control.launch.py`는 플러그인 YAML을 코드에 고정해 넘기므로, 이를 복사한 `rl_sim.launch.py`가 같은 컨트롤러·MuJoCo 설정에 자유 물체 플러그인의 파라미터 YAML을 하나 더 전달한다. 예를 들어 `body_names`에 `cube_red`, `cube_green`, `cube_blue`, `frame_id`에 `base_link`(MuJoCo 바디 이름)를 지정한다. 토픽 이름 파라미터는 기동 후 `ros2 param list`로 확인한 값을 쓰며 `/rl/cube_states`로 맞춘다. 서비스·메시지 정의는 설치본에서 확인했으므로 별도 릴리스 교체는 필요 없다. 한 축으로 조금 이동하고 그리퍼를 열고 닫는 명령을 각각 토픽으로 보내 FK 변화 방향, 큐브 상태 시각, 지정 물리 시간 경과를 확인한다. `ResetWorld`의 `state_overrides.free_joints`로 큐브를 옮겨 배치가 반영되는지도 함께 확인한다.
3. **환경 검증**. 시작 위치 중복·충돌을 배제하고 `reset(seed)`의 재현성을 확인한다. 두 작업의 성공 궤적과 실패 반례를 같은 명령 토픽으로 실행한 뒤 SB3의 `check_env`를 통과시킨다. [SB3 사용자 정의 환경 검사](https://stable-baselines3.readthedocs.io/en/master/guide/custom_env.html)
4. **학습 전후 평가**. Pick-and-place부터 시작한다. 학습 전 정책으로 평가 시드의 기준값을 남기고, 짧은 학습에서 보상·성공률·초당 환경 스텝을 확인해 마감까지 가능한 학습량을 정한다. 같은 ROS 월드는 학습과 평가가 순서대로 사용한다. 체크포인트를 저장한 뒤 평가 프로세스가 모델을 불러와 `deterministic=True`와 같은 평가 시드로 반복한다. 평가 시드는 학습 시드와 분리한다. 쌓기에도 같은 절차를 적용한다. 체크포인트, 설정·시드, 성공 횟수/시도 횟수, 실패 단계는 `src/so_arm_rl/runs/<실험 이름>/`에 보관한다. 이 경로는 `./src` 마운트 안이라 호스트에 그대로 남으며 `.gitignore`로 제외한다. 대표 영상은 현재 컨테이너에 headless 렌더링 설정이 없으므로, 기록 방식(뷰어 화면 녹화 등)을 평가 단계에서 정한다.

## 7. 구현 상태와 운영 주의

`so_arm_rl` 패키지·launch·어댑터·env·tasks·train/eval 스크립트와 `config/ppo_pick_place.yaml`·`ppo_stack.yaml`이 있다. 컨테이너 `so_arm_jazzy_ppo`에서 `pytest test/` **29 passed**.

| 실험 | timesteps | 처리량 | baseline | eval | 비고 |
|---|---|---|---|---|---|
| `runs/smoke/` | 128 | ~2.5→13 steps/s | 0/1 | 0/2 | 파이프라인 스모크 |
| `runs/pick_place_v1/` | 4096 | ~13.8 steps/s | 0/2 | **0/10** (전부 approach) | `ep_rew_mean`≈-1.0 정체 |
| `runs/pick_place_v2/` | 16384 | ~16.1 steps/s | 0/2 | **0/5** approach | `approach_abs` 추가해도 `ep_rew_mean`≈-24 정체 |
| `runs/pick_place_v3/` | 32768 (학습 중) | — | — | — | 동일 설정, 샘플 2배 |
| heuristic | — | — | — | 접근·grasp 가능, lift 유지 불안정 | `scripts/run_heuristic.py`. step마다 `ensure_controller_active`. gripper margin **1.5e-2** rad |

보상: 매 스텝 `approach * Δd + (−approach_abs * d_ee)`. 방향 추종 진단(`_diag_approach`)은 0.30→0.07 m 접근 가능(IK 실패 0). PPO 0성공은 탐색·샘플 부족 쪽이 크다.

운영에서 확인한 제약:

- **그리퍼 한계 여유**. URDF gripper upper에 붙이면 `joint_trajectory_controller`가 `unconfigured`로 떨어질 수 있다. `action_mapping.py`는 한계 안쪽 **1.5e-2 rad**로 클리핑한다. `env.step`마다 `ensure_controller_active()`로 복구한다.
- **컨트롤러 복구**. `sim_manager.ensure_controller_active()`가 `unconfigured`면 configure+activate를 시도한다. `use_sim_time`이므로 **pause 후** `pump_sim`으로 전환 서비스를 처리한다. free-running일 때 `list_controllers`에는 advance를 쓰지 않는다.
- **물리 진행**. `step_simulation`은 pause 상태에서만 성공한다. 관측 토픽도 pause 뒤 `advance`로 밀어 준다.
- **명령 경로**. RL은 `/so_arm_controller/joint_trajectory`에 직접 발행한다. `joint_trajectory_bridge`의 `joint_commands`에는 발행하지 않는다.
- **비대화형 실행**. `docker exec`에서는 `/home/ubuntu/.venvs/soarm-ppo/bin/python`을 직접 쓴다.

```bash
# 시뮬레이터 (컨테이너)
ros2 launch so_arm_rl rl_sim.launch.py mujoco_headless:=true

# 검사·학습·평가
cd /ros2_ws/src/so_arm_rl
/home/ubuntu/.venvs/soarm-ppo/bin/python -m pytest -q test/
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/check_env.py --task pick_place
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/train_ppo.py --config config/ppo_pick_place.yaml --run-name pick_place_v1 --timesteps 4096
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/eval_ppo.py --run-name pick_place_v1 --episodes 10
```
