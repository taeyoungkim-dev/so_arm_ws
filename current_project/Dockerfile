# ============================================================================
# SO-ARM-101 ROS 2 기반 PPO 시뮬레이션 환경 (current_project 전용)
#   - 상위 폴더(so_arm_ws)의 Dockerfile 내용을 계승하고 PPO용 의존성을 추가한 독립 이미지
#   - 설계 근거: current_enviroment.md (5장 의존성), current_goal.md
# ============================================================================

# 1. Open Robotics 공식 ROS 2 Jazzy 데스크톱 이미지 (Ubuntu 24.04 + RViz2 + colcon 포함)
FROM osrf/ros:jazzy-desktop

# 2. apt 설치 중 시간대 선택 같은 대화형 프롬프트 방지
ENV DEBIAN_FRONTEND=noninteractive

# 3. 기본 개발 도구 및 sudo 설치 후 apt 캐시 삭제(이미지 용량 최소화)
RUN apt-get update && apt-get install -y --no-install-recommends \
    sudo \
    git \
    vim \
    tmux \
    python3-pip \
    python3-venv \
    usbutils \
    && rm -rf /var/lib/apt/lists/*

# 3-2. ros2_control, MuJoCo 연동 플러그인, Pinocchio(기구학/동역학) 설치
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-ros2controlcli \
    ros-jazzy-xacro \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-pinocchio \
    ros-jazzy-joy \
    ros-jazzy-joy-teleop \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-mujoco-ros2-control \
    ros-jazzy-mujoco-ros2-control-plugins \
    libfcl-dev \
    && rm -rf /var/lib/apt/lists/*

# 3-3. [Underlay] 수정할 일 없는 외부 레포 3종을 이미지 내부(/underlay_ws)에 클론
#      기본 브랜치를 가져오므로, 실험 재현을 위해 클론한 커밋 해시를 이미지 안에 기록한다.
#      확인: cat /underlay_ws/UNDERLAY_COMMITS.txt
WORKDIR /underlay_ws/src
RUN git clone https://github.com/adityakamath/so_arm_ros2.git \
    && git clone --recursive https://github.com/adityakamath/sts_hardware_interface.git \
    && git clone https://github.com/adityakamath/mujoco_ros2_plugins.git \
    && for repo in so_arm_ros2 sts_hardware_interface mujoco_ros2_plugins; do \
         echo "$repo $(git -C $repo rev-parse HEAD)"; \
       done > /underlay_ws/UNDERLAY_COMMITS.txt

# 3-4. [Underlay] rosdep 및 Python 외부 의존성 설치
WORKDIR /underlay_ws
RUN apt-get update \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages \
    -r /underlay_ws/src/so_arm_ros2/so_arm_control/requirements.txt \
    -r /underlay_ws/src/so_arm_ros2/so_arm_mujoco/requirements.txt \
    -r /underlay_ws/src/so_arm_ros2/so_arm_mujoco/requirements-gym.txt

# 4. [Underlay] 외부 패키지 사전 빌드 (Dockerfile 기본 셸은 sh이므로 bash -c 사용)
RUN bash -c "source /opt/ros/jazzy/setup.bash \
    && colcon build --packages-up-to so_arm_bringup mujoco_ros2_plugins"

# 5. Ubuntu 24.04 기본 계정(ubuntu, UID 1000)에 sudo 및 USB 시리얼(dialout) 권한 부여
RUN usermod -aG sudo,dialout ubuntu \
    && echo "ubuntu ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers

# 6. ROS 2 워크스페이스(Overlay) 생성 및 소유권 부여
#    /ros2_ws/src 는 compose.yaml 에서 호스트의 current_project/src 로 연결된다.
RUN mkdir -p /ros2_ws/src /ros2_ws/build /ros2_ws/install /ros2_ws/log \
    && chown -R ubuntu:ubuntu /ros2_ws

# 7. 컨테이너 기본 사용자 및 작업 경로 설정
USER ubuntu
WORKDIR /ros2_ws

# 8. [PPO] ROS 시스템 Python과 호환되는 가상환경에 SB3 + CPU용 PyTorch 설치
#    - --system-site-packages: apt의 rclpy, pinocchio 등을 같은 인터프리터에서 import
#    - NumPy/Gymnasium 버전은 제약 파일로 고정해 기존 이미지 버전을 깨지 않는다.
#    - 첫 단일 환경은 CPU로 실행해 환경 처리량을 측정한다(current_enviroment.md 5장).
RUN bash -c "set -e \
    && source /opt/ros/jazzy/setup.bash \
    && source /underlay_ws/install/setup.bash \
    && /usr/bin/python3 -m venv --system-site-packages /home/ubuntu/.venvs/soarm-ppo \
    && source /home/ubuntu/.venvs/soarm-ppo/bin/activate \
    && python -m pip list --format=freeze | grep -Ei '^(numpy|gymnasium)==' > /tmp/soarm-ppo-constraints.txt \
    && cat /tmp/soarm-ppo-constraints.txt \
    && python -m pip install --no-cache-dir -c /tmp/soarm-ppo-constraints.txt \
         --index-url https://download.pytorch.org/whl/cpu torch \
    && python -m pip install --no-cache-dir -c /tmp/soarm-ppo-constraints.txt stable-baselines3 \
    && (python -m pip check || echo '[WARN] pip check 가 충돌을 보고함: 위 출력 확인') \
    && python -c 'import rclpy, pinocchio, gymnasium, mujoco, torch, stable_baselines3; print(\"PPO env import OK\")'"

# 9. 새 터미널을 열 때마다 ROS 2 Jazzy 환경과 PPO venv가 자동 로드되도록 .bashrc에 등록
RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "source /underlay_ws/install/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "source /home/ubuntu/.venvs/soarm-ppo/bin/activate" >> /home/ubuntu/.bashrc
