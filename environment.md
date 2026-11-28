# SO-ARM-101 개발 환경 및 기술 스택 정리

## 1. 기술 스택 (Tech Stack)

| 영역 | 구성 요소 | 역할 |
|---|---|---|
| **OS & 미들웨어** | Ubuntu 24.04 / ROS 2 Jazzy (`osrf/ros:jazzy-desktop`) | 로봇 제어 미들웨어, RViz2 시각화, `colcon` 빌드 시스템 |
| **컨테이너 & 인프라** | Docker, Docker Compose, NVIDIA Container Toolkit | 개발 환경 격리 및 재현, RTX 3060 GPU 가속, X11 GUI 출력 |
| **워크스페이스 아키텍처** | Underlay(`/underlay_ws`) + Overlay(`/ros2_ws`) + Named Volume | 외부 드라이버는 이미지에 고정, 사용자 코드(`./src`)만 호스트와 Bind Mount 연동, 빌드 산출물(`ros2_build`, `ros2_install`, `ros2_log`)은 Docker 볼륨에 보존 |
| **물리 시뮬레이션 & 제어** | MuJoCo, `ros2_control`, Pinocchio, FCL | 물리 엔진 연동, 하드웨어 추상화 제어기(`JointTrajectoryController`), 기구학/동역학 연산, 자가 충돌 감지 |
| **개발 언어 & 도구** | Python 3 (`ament_python`), VS Code(호스트), `tmux`, `vim` | 커스텀 제어 노드 개발 및 컨테이너 터미널 기반 빌드·실행 |

---

## 2. 사용 중인 GitHub 레포지토리 (Underlay)

아래 외부 레포지토리 3종은 `Dockerfile` 빌드 시점에 이미지 내부(`/underlay_ws/src`)로 클론되어 사전 빌드(`colcon build --packages-up-to so_arm_bringup mujoco_ros2_plugins`)된 상태로 고정되어 있습니다.

| 레포지토리 | 주요 포함 패키지 | 역할 |
|---|---|---|
| [`adityakamath/so_arm_ros2`](https://github.com/adityakamath/so_arm_ros2) | `so_arm_description`, `so_arm_control`, `so_arm_bringup`, `so_arm_mujoco` *(※ `so_arm_moveit`은 빌드 제외)* | SO-ARM-100/101 URDF·메쉬, `ros2_control` 설정, Pinocchio IK 및 충돌 감지, MuJoCo 모델·아레나 씬·Gymnasium 환경 |
| [`adityakamath/sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface) | `sts_hardware_interface` | Feetech STS3215 서보 모터용 `ros2_control` 실물 하드웨어 드라이버 (`--recursive` 클론) |
| [`adityakamath/mujoco_ros2_plugins`](https://github.com/adityakamath/mujoco_ros2_plugins) | `mujoco_ros2_plugins` | MuJoCo 시뮬레이션용 `/emergency_stop` 서비스 등 확장 플러그인 |

---

## 3. 설치된 패키지 및 라이브러리

### 3-1. ROS 2 공식 패키지 및 시스템 라이브러리 (`apt`)
* **제어 프레임워크:** `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-ros2controlcli`
* **MuJoCo 연동:** `ros-jazzy-mujoco-ros2-control`, `ros-jazzy-mujoco-ros2-control-plugins`
* **기구학·URDF·시각화:** `ros-jazzy-pinocchio`, `ros-jazzy-xacro`, `ros-jazzy-joint-state-publisher-gui`
* **입력·데이터 기록:** `ros-jazzy-joy`, `ros-jazzy-joy-teleop`, `ros-jazzy-rosbag2-storage-mcap`
* **시스템 라이브러리 및 CLI 도구:** `libfcl-dev`, `usbutils`, `python3-pip`, `python3-venv`, `git`, `vim`, `tmux`, `sudo` *(외 `rosdep install`로 해소된 하위 의존성 포함)*

### 3-2. Python 외부 패키지 (`pip`)
각 Underlay 패키지의 `requirements*.txt`를 통해 이미지 내부 시스템 Python에 영구 설치되었습니다.
* **`so_arm_control/requirements.txt`:** `python-fcl` (충돌 감지), `numpy-stl` (STL 메쉬 파싱)
* **`so_arm_mujoco/requirements.txt`:** `mujoco` (물리 엔진), `glfw` (네이티브 뷰어)
* **`so_arm_mujoco/requirements-gym.txt`:** `gymnasium` (향후 RL 환경 확장용)

### 3-3. 사용자 커스텀 패키지 (Overlay, `~/workspace/so_arm_ws/src`)
호스트의 `./src`와 컨테이너의 `/ros2_ws/src`가 Bind Mount로 실시간 연결되어 있으며, GitHub으로 직접 관리할 영역입니다.
* **`so_arm_custom_control` (`ament_python`):** 직접 구현할 FK/IK·궤적·제어 노드 전용 패키지
  * **의존성:** `rclpy`, `control_msgs`, `trajectory_msgs`, `sensor_msgs`, `builtin_interfaces`

---

## 4. 워크스페이스 & 환경 로드 계층 구조

```text
1층 (Base)     : /opt/ros/jazzy       ← 공식 ROS 2 Jazzy Desktop + apt 패키지
2층 (Underlay) : /underlay_ws/install ← 외부 레포 3종 (Dockerfile 내부 빌드·박제)
3층 (Overlay)  : /ros2_ws/install     ← 사용자 커스텀 패키지 (Docker Named Volume에 보존)
```

* 컨테이너 접속 시 `/home/ubuntu/.bashrc`가 1층 → 2층 → 3층 순서로 자동 `source`합니다.
* 빌드 산출물(`build`, `install`, `log`)은 Docker Named Volume(`ros2_build`, `ros2_install`, `ros2_log`)에 저장되므로 호스트 디렉터리와 Git 저장소를 오염시키지 않으면서도 컨테이너 재기동 후 재사용할 수 있습니다.

---

## 5. 주요 ROS 2 제어 인터페이스 요약

* **시뮬레이터 실행 명령어:**
  ```bash
  ros2 launch so_arm_control control.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true
  ```
* **기본 활성 컨트롤러 (`active`):** `so_arm_controller`, `joint_state_broadcaster`, `state_interfaces_broadcaster`
* **대기 컨트롤러 (`inactive`):** `arm_trajectory_controller`, `gripper_controller`, `forward_position_controller`
* **제어 액션 서버:** `/so_arm_controller/follow_joint_trajectory`
* **상태 피드백 토픽:** `/joint_states` *(※ 메시지의 `name` 배열이 알파벳 순으로 들어오므로 관절 이름 기준 매핑 필수)*