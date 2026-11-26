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
WORKDIR /underlay_ws/src
RUN git clone https://github.com/adityakamath/so_arm_ros2.git \
    && git clone --recursive https://github.com/adityakamath/sts_hardware_interface.git \
    && git clone https://github.com/adityakamath/mujoco_ros2_plugins.git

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

# 6. ROS 2 워크스페이스 생성 및 소유권 부여
RUN mkdir -p /ros2_ws/src /ros2_ws/build /ros2_ws/install /ros2_ws/log \
    && chown -R ubuntu:ubuntu /ros2_ws

# 7. 컨테이너 기본 사용자 및 작업 경로 설정
USER ubuntu
WORKDIR /ros2_ws

# 8. 새 터미널을 열 때마다 ROS 2 Jazzy 환경이 자동 로드되도록 .bashrc에 등록
RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "source /underlay_ws/install/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> /home/ubuntu/.bashrc
