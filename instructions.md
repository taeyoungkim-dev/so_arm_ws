# SO-ARM-101 개발 환경 실행 및 명령어 가이드

> **명령어 실행 위치 구분**
> * **[호스트]**: Ubuntu 호스트 PC 터미널 (`~/workspace/so_arm_ws`)에서 실행
> * **[컨테이너]**: Docker 컨테이너 내부 터미널 (`ubuntu@...:/ros2_ws$`)에서 실행

---

## 1. 작업 시작 전 사전 준비 [호스트]

호스트 PC를 재부팅한 뒤 처음 컨테이너를 띄울 때는, GUI 창(MuJoCo, RViz2)이 호스트 모니터에 표시되도록 X11 권한을 한 번 허용해 줍니다.

```bash
cd ~/workspace/so_arm_ws
xhost +local:docker
```

---

## 2. Docker 컨테이너 수명주기 관리 [호스트]

### ① 이미지에서 컨테이너 생성 및 백그라운드 실행
이미 구워둔 이미지(`so_arm_jazzy:latest`)로 컨테이너를 백그라운드에 띄웁니다.

```bash
cd ~/workspace/so_arm_ws
docker compose up -d
```

* **`Dockerfile`을 수정했을 때** (이미지 재빌드 후 컨테이너 갱신):
  ```bash
  docker compose up -d --build
  ```

### ② 이미 켜진 컨테이너에 터미널 띄우기 (다중 접속)
실행 중인 컨테이너(`ros2_jazzy`) 안으로 새 bash 터미널을 엽니다. 시뮬레이터와 제어 노드를 동시에 띄울 때, **호스트에서 새 터미널 탭을 열어 이 명령어를 반복 실행**하면 됩니다.

```bash
cd ~/workspace/so_arm_ws
docker compose exec ros2_jazzy bash
```

### ③ 컨테이너는 유지한 채 현재 터미널만 닫기 [컨테이너]
컨테이너 내부 터미널에서 빠져나와도 백그라운드 컨테이너는 꺼지지 않고 계속 유지됩니다.

```bash
exit
```
*(단축키: `Ctrl + D`)*

### ④ 컨테이너 종료 및 삭제
작업이 완전히 끝났을 때 컨테이너를 끄고 삭제합니다. 호스트의 `src/` 코드와 Named Volume(`ros2_build`, `ros2_install`, `ros2_log`)에 저장된 빌드 결과물은 그대로 보존됩니다.

```bash
cd ~/workspace/so_arm_ws
docker compose down
```

* **일시 정지 / 재시작** (컨테이너 상태 그대로 잠시 멈추고 싶을 때):
  ```bash
  docker compose stop
  docker compose start
  ```
* **컨테이너 + 빌드 볼륨까지 완전 초기화 (주의):**
  ```bash
  docker compose down -v
  ```

### ⑤ 실행 중인 컨테이너 상태 확인
```bash
docker ps       # 현재 켜진 컨테이너만 확인
docker ps -a    # 중지된 컨테이너까지 모두 확인
```

### 한눈에 보는 Docker 명령어 요약

| 상황 | 실행 위치 | 명령어 | 비고 |
|---|---|---|---|
| 컨테이너 최초/재실행 | 호스트 | `docker compose up -d` | 백그라운드 실행 |
| 새 터미널 탭 추가 접속 | 호스트 | `docker compose exec ros2_jazzy bash` | 여러 개 동시 접속 가능 |
| 터미널만 나가기 (컨테이너 유지) | 컨테이너 | `exit` (또는 `Ctrl + D`) | 컨테이너 계속 살아있음 |
| 컨테이너 정지 (삭제 안 함) | 호스트 | `docker compose stop` | `start`로 즉시 재개 |
| 컨테이너 꺼서 삭제 | 호스트 | `docker compose down` | `src/`와 빌드 볼륨은 유지 |
| 이미지 재빌드 + 재실행 | 호스트 | `docker compose up -d --build` | `Dockerfile` 수정 시 사용 |

---

## 3. SO-ARM-101 시뮬레이션 실행 명령어 [컨테이너]

### ① 제어기 서버 + MuJoCo 시뮬레이터 실행 (커스텀 제어 개발용, 기본)
실물과 동일한 `ros2_control` 제어기 스택을 MuJoCo 시뮬레이터에 연결해 띄웁니다. `mujoco_arena:=true` 옵션을 붙이면 파지 테스트용 큐브와 트레이가 함께 로드됩니다.

```bash
# 큐브 + 트레이 아레나 씬 포함
ros2 launch so_arm_control control.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true

# 기본 로봇 단품 씬
ros2 launch so_arm_control control.launch.py ros2_control_hardware_type:=mujoco
```

### ② 텔레옵 + MuJoCo 통합 실행
```bash
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true
```

### ③ Standalone 키보드 IK 제어 체험 (ROS 2 없이 MuJoCo 단독)
```bash
python3 -m so_arm_mujoco.teleop_ik --model so101 --scene arena
```
* **방향키 / `Shift` + 상·하:** 엔드 이펙터 X / Y / Z 이동
* **`Shift` + 좌·우:** 손목 회전
* **`Z` (누르고 있기):** 그리퍼 닫기
* **`M`:** 개별 관절 슬라이더 모드 전환 / **`Space`:** 비상정지(토크 해제)

### ④ RViz2 단독 실행 (GUI 및 GPU 렌더링 확인)
```bash
rviz2
```

---

## 4. ROS 2 제어 상태 확인 및 디버깅 [컨테이너]

시뮬레이터가 켜진 상태에서 두 번째 컨테이너 터미널을 열어 확인합니다.

```bash
# 1. 활성화된 ros2_control 컨트롤러 목록 확인
ros2 control list_controllers

# 2. 사용 가능한 액션 서버 목록 확인 (/so_arm_controller/follow_joint_trajectory 등)
ros2 action list

# 3. 현재 6개 관절의 각도(position), 속도(velocity), 토크(effort) 1회 출력
ros2 topic echo /joint_states --once

# 4. 현재 토픽 목록 확인
ros2 topic list

# 5. 설치된 SO-ARM 관련 ROS 2 패키지 확인 (Underlay + Overlay)
ros2 pkg list | grep so_arm

# 6. URDF 조인트/링크 정보 확인
ros2 param get /robot_state_publisher robot_description | grep -E "<joint |<origin |<axis |<parent |<child "
```

---

## 5. Overlay(내 코드) 빌드 및 실행 [컨테이너]

호스트의 `~/workspace/so_arm_ws/src`에서 코드를 작성한 뒤, 컨테이너 내부(`/ros2_ws`)에서 빌드하고 실행합니다.

```bash
# 1. 커스텀 패키지 빌드 (--symlink-install로 Python 파일 수정 시 즉시 반영)
cd /ros2_ws
colcon build --symlink-install --packages-select so_arm_custom_control

# 2. 최초 빌드 직후 현재 터미널에 환경 반영 (새로 여는 터미널은 .bashrc가 자동 로드)
source /ros2_ws/install/setup.bash

# 3. 커스텀 노드 실행
ros2 run so_arm_custom_control joint_trajectory_node
```

> **언제 다시 `colcon build`를 해야 하나요?**
> * 기존 `.py` 파일 내부 로직만 수정했을 때: **`--symlink-install` 덕분에 재빌드 불필요** (바로 `ros2 run` 재실행)
> * 새 `.py` 파일 추가, `setup.py`의 `entry_points` 수정, `package.xml` 변경 시: **`colcon build` 1회 실행 필요**

---

## 6. 자주 겪는 문제 빠른 해결

* **`permission denied ... /var/run/docker.sock` 에러 발생 시 [호스트]:**
  * 임시 해결: `newgrp docker` 실행 후 다시 시도
  * 영구 해결: Ubuntu 로그아웃 후 재로그인(또는 재부팅)
* **MuJoCo나 RViz2 창이 뜨지 않거나 `cannot open display` 에러 시 [호스트]:**
  * 호스트 터미널에서 `xhost +local:docker`를 다시 실행
* **실행 중인 ROS 2 노드나 시뮬레이터 강제 종료 [컨테이너]:**
  * 해당 터미널에서 `Ctrl + C`