# SO-ARM PPO 실행 명령어

호스트 경로: `current_project/`  
컨테이너: `so_arm_jazzy_ppo` (`ROS_DOMAIN_ID=1`)  
호스트 `./src` ↔ 컨테이너 `/ros2_ws/src`  
산출물: `src/so_arm_rl/runs/<실험이름>/` (마운트되어 호스트에 그대로 남음)

학습·평가는 **같은** MuJoCo+ROS 시뮬레이터 위에서 돌아간다. 별도 추론 전용 컨테이너는 없다.  
비대화형 `docker exec`에서는 venv Python을 직접 쓴다: `/home/ubuntu/.venvs/soarm-ppo/bin/python`

---

## 1. 학습 환경 구성

### 1.1 이미지 빌드·컨테이너 기동 (호스트)

```bash
cd /home/taeyoung/workspace/so_arm_ws/current_project
docker compose up -d --build
```

### 1.2 컨테이너 접속

```bash
docker compose exec ros2_jazzy_ppo bash
# 또는
docker exec -it so_arm_jazzy_ppo bash
```

대화형 셸에서는 `~/.bashrc`가 venv를 활성화한다. 아래부터는 **컨테이너 안** 명령이다.

### 1.3 ROS·오버레이 로드

```bash
source /opt/ros/jazzy/setup.bash
source /underlay_ws/install/setup.bash
source /ros2_ws/install/setup.bash   # 아직 빌드 전이면 생략
```

### 1.4 `so_arm_rl` 패키지 빌드 (코드·launch 변경 후)

```bash
cd /ros2_ws
colcon build --symlink-install --packages-select so_arm_rl
source /ros2_ws/install/setup.bash
```

### 1.5 시뮬레이터 기동 (터미널 A, 유지)

```bash
source /opt/ros/jazzy/setup.bash
source /underlay_ws/install/setup.bash
source /ros2_ws/install/setup.bash
ros2 launch so_arm_rl rl_sim.launch.py mujoco_headless:=true
```

뷰어가 필요하면 `mujoco_headless:=false`.

기동 확인 (다른 터미널):

```bash
source /opt/ros/jazzy/setup.bash
source /underlay_ws/install/setup.bash
source /ros2_ws/install/setup.bash
ros2 control list_controllers
# so_arm_controller … active
# joint_state_broadcaster … active
```

### 1.6 (선택) 환경·테스트 점검

```bash
cd /ros2_ws/src/so_arm_rl
/home/ubuntu/.venvs/soarm-ppo/bin/python -m pytest -q test/
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/check_env.py --task pick_place
```

---

## 2. 학습

시뮬레이터(§1.5)가 **이미 떠 있는** 상태에서 다른 터미널(또는 `docker exec`)로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source /underlay_ws/install/setup.bash
source /ros2_ws/install/setup.bash
cd /ros2_ws/src/so_arm_rl

# Pick-and-place (설정 기본 timesteps는 config 파일 값)
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/train_ppo.py \
  --config config/ppo_pick_place.yaml \
  --run-name pick_place_v1

# timesteps만 덮어쓰기
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/train_ppo.py \
  --config config/ppo_pick_place.yaml \
  --run-name pick_place_v1 \
  --timesteps 16384

# 쌓기
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/train_ppo.py \
  --config config/ppo_stack.yaml \
  --run-name stack_v1
```

산출물 (`runs/<run-name>/`):

| 파일 | 내용 |
|---|---|
| `config.yaml`, `rl_env.yaml` | 실험에 쓴 설정 사본 |
| `baseline_eval.json` | 학습 전 정책 평가 |
| `model.zip` | 최종 모델 |
| `checkpoints/` | 중간 체크포인트 |
| `train_summary.json` | timesteps, 경과 시간, steps/s |

호스트에서 확인: `current_project/src/so_arm_rl/runs/<run-name>/`

---

## 3. 추론(평가) 환경 구성

학습과 **동일**하다.

1. 컨테이너가 켜져 있어야 한다 (§1.1).
2. `source` 세 줄 (§1.3).
3. 시뮬레이터 `rl_sim.launch.py`가 떠 있어야 한다 (§1.5).  
   학습 직후라면 같은 시뮬 세션을 그대로 써도 된다.
4. 평가할 `runs/<run-name>/model.zip`이 있어야 한다.

별도 이미지·compose 프로파일은 없다.

---

## 4. 추론(평가)

```bash
source /opt/ros/jazzy/setup.bash
source /underlay_ws/install/setup.bash
source /ros2_ws/install/setup.bash
cd /ros2_ws/src/so_arm_rl

# deterministic=True, config의 eval_seeds 사용
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/eval_ppo.py \
  --run-name pick_place_v1 \
  --episodes 10

# 특정 체크포인트
/home/ubuntu/.venvs/soarm-ppo/bin/python scripts/eval_ppo.py \
  --run-name pick_place_v1 \
  --model runs/pick_place_v1/checkpoints/ppo_2048_steps.zip \
  --episodes 10
```

결과: `runs/<run-name>/eval.json` (`success_count` / `success_total`, 에피소드별 phase·obj_err).

---

## 5. 호스트에서 한 줄로 실행하는 예

컨테이너·시뮬이 이미 떠 있을 때:

```bash
# 학습
docker exec so_arm_jazzy_ppo bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /underlay_ws/install/setup.bash
  source /ros2_ws/install/setup.bash
  cd /ros2_ws/src/so_arm_rl
  PYTHONUNBUFFERED=1 /home/ubuntu/.venvs/soarm-ppo/bin/python scripts/train_ppo.py \
    --config config/ppo_pick_place.yaml --run-name pick_place_v1 --timesteps 4096
'

# 평가
docker exec so_arm_jazzy_ppo bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /underlay_ws/install/setup.bash
  source /ros2_ws/install/setup.bash
  cd /ros2_ws/src/so_arm_rl
  PYTHONUNBUFFERED=1 /home/ubuntu/.venvs/soarm-ppo/bin/python scripts/eval_ppo.py \
    --run-name pick_place_v1 --episodes 10
'
```

시뮬만 백그라운드로 띄우기:

```bash
docker exec -d so_arm_jazzy_ppo bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /underlay_ws/install/setup.bash
  source /ros2_ws/install/setup.bash
  ros2 launch so_arm_rl rl_sim.launch.py mujoco_headless:=true
'
```

---

## 6. 주의

- 상위 워크스페이스 컨테이너(`so_arm_jazzy`, `ROS_DOMAIN_ID=0`)와 **동시에** 써도 DDS는 도메인으로 분리된다. PPO는 반드시 `so_arm_jazzy_ppo`를 쓴다.
- 학습·평가는 시뮬이 pause/step 모드로 동작한다. `so_arm_controller`가 `unconfigured`면 env가 `ensure_controller_active()`로 복구를 시도한다.
- GPU는 compose에 할당되어 있으나 현재 PPO는 `device: cpu` 설정이다.
- 실물 ACT 추론은 이 문서 범위 밖(기존 LeRobot 환경)이다.
