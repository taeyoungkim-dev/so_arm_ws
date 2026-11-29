# PPO 학습: 입출력·보상·평가 지표

정책은 Stable-Baselines3 `PPO("MlpPolicy")`다. 관측은 `float32[26]`, 행동은 `float32[4]`(각 성분 `[-1, 1]`). 물리·명령은 ROS 2 MuJoCo 시뮬레이터에서 처리하고, 신경망은 관측→행동만 학습한다.

구현: `observation.py`, `action_mapping.py`, `tasks/pick_place.py`(·`stack.py`), `scripts/train_ppo.py`, `scripts/eval_ppo.py`.

---

## 1. 신경망 입력 (observation)

차원 **26**. `ObservationBuilder.build()`가 매 스텝 만든다. 좌표계는 `base_link` 기준, 단위는 m / rad / s.

| 인덱스 | 길이 | 내용 |
|---|---|---|
| 0–5 | 6 | 관절각 `q` (`shoulder_pan` … `gripper`) |
| 6–11 | 6 | 관절속도 `dq` |
| 12–14 | 3 | 말단→옮길 큐브 벡터 `cube.p − ee` |
| 15–17 | 3 | 큐브→목표 벡터 `goal_xyz − cube.p` |
| 18–20 | 3 | 옮길 큐브 선속도 |
| 21–24 | 4 | 단계 플래그 `[grasped, lifted, in_goal, released]` (0/1) |
| 25 | 1 | 성공 조건 유지 시간 `hold_s` (s) |

말단 위치 `ee`는 Pinocchio FK(`end_effector_link`)다. 쌓기 작업도 같은 26차원 형식을 쓰며, 옮길 큐브·목표만 장면 계획(`Plan`)에 따라 바뀐다.

---

## 2. 신경망 출력 (action)

차원 **4**, `Box(-1, 1)`.

| 성분 | 의미 | 환경에서의 변환 |
|---|---|---|
| `a[0]` | dx | × `max_delta_m[0]` → 베이스 좌표계 X 이동 (m/정책스텝) |
| `a[1]` | dy | × `max_delta_m[1]` |
| `a[2]` | dz | × `max_delta_m[2]` |
| `a[3]` | g | `-1`=열림, `+1`=닫힘. 그리퍼 관절각으로 선형 매핑 |

기본 `max_delta_m`는 `rl_env.yaml`의 `[0.025, 0.025, 0.025]`.  
변환 후 Pinocchio IK로 팔 5관절 목표를 구하고, `/so_arm_controller/joint_trajectory`로 발행한다. IK 실패 시 팔은 현재 자세 유지, 그리퍼만 갱신한다. 그리퍼는 URDF 한계 안쪽 **1.5e-2 rad**로 클리핑한다.

정책 주기 기본 10 Hz. 한 행동마다 제어 주기 여러 번을 pause 상태에서 `step_simulation`으로 진행한다.

---

## 3. 보상 함수

가중치는 `rl_env.yaml`의 `reward_weights`(기본값 아래). 매 정책 스텝마다 스칼라 `r`을 더한다.

### 3.1 Pick-and-place (`tasks/pick_place.py`)

\[
\begin{aligned}
r &= -w_{\text{step}} \\
&\quad + w_{\text{approach}}\cdot(d_{\text{ee,prev}}-d_{\text{ee}}) \\
&\quad - w_{\text{approach\_abs}}\cdot d_{\text{ee}} \\
&\quad + w_{\text{lift}}\cdot\mathbf{1}[\text{방금 lifted}] \\
&\quad + w_{\text{carry}}\cdot(d_{\text{goal,prev}}-d_{\text{goal}})\cdot\mathbf{1}[\text{lifted}] \\
&\quad + w_{\text{place}}\cdot\mathbf{1}[\text{방금 released}]
\end{aligned}
\]

- \(d_{\text{ee}}=\|ee - cube\|\), \(d_{\text{goal}}=\|cube - goal\|\)
- 거리 **개선량**(줄어든 만큼 +)과 절대 거리 패널티(`approach_abs`)를 함께 씀
- 기본 가중치: `approach=1`, `approach_abs=0.5`, `lift_bonus=1`, `carry=1`, `place_bonus=5`, `step_penalty=0.01`

**성공(terminated)**: 들어 올린 이력이 있고, 큐브가 트레이 안·바닥 높이이며, 그리퍼가 열리고 말단이 멀어졌으며, 속도가 작은 상태가 `hold_s` 이상 유지.  
**실패**: 큐브가 작업 영역 밖으로 크게 이탈.

### 3.2 쌓기 (`tasks/stack.py`)

스텝 패널티 + 위·아래 큐브 수평 정렬·높이 오차 개선(`carry` 가중) + 놓기 보너스. 성공은 정렬·높이·정지·그리퍼 이격을 **연속 2초**(`stack_hold_s`) 유지.

---

## 4. 학습이 잘 됐는지 볼 값

학습 중 로그는 SB3 표, 종료 후는 `runs/<이름>/` JSON이다. **과제 성공률과 학습 보상은 따로** 본다.

### 4.1 학습 중 (콘솔 / SB3)

| 지표 | 잘 될 때 | 비고 |
|---|---|---|
| `rollout/ep_rew_mean` | 초반보다 **상승** (덜 음수 → 양수 쪽) | pick_place는 거리 패널티 때문에 초반 큰 음수(~−20대)일 수 있음. **추세**가 중요 |
| `rollout/ep_len_mean` | 성공이 늘면 조기 종료로 **짧아질 수** 있음 | 상한은 `episode_steps` |
| `train/explained_variance` | 0에 가깝거나 **양수·상승** | 음수가 오래 유지되면 value 학습 부진 |
| `train/approx_kl`, `clip_fraction` | 과도하게 크지 않음 | 너무 0이면 정책이 거의 안 바뀜 |
| `time/fps` | 기록용 (현재 CPU ~10–16 steps/s) | 처리량 |

### 4.2 학습 종료 직후 파일

| 파일 | 볼 것 |
|---|---|
| `train_summary.json` | `total_timesteps`, `steps_per_sec`, `baseline_success` |
| `baseline_eval.json` | 학습 **전** 랜덤/미학습 정책 성공 횟수 |
| `model.zip` / `checkpoints/` | 저장 여부 (없으면 학습이 중간에 죽은 것) |

### 4.3 평가 (`eval_ppo.py` → `eval.json`) — 최종 판단

학습과 **겹치지 않는** `eval_seeds`로 `deterministic=True` 평가한다.

| 필드 | 의미 | 잘 됐을 때 |
|---|---|---|
| `success_count / success_total` | **주 지표** | 목표: 조건별 평가 분모 공개 (예: 10회 중 몇 회). baseline보다 높아야 함 |
| `episodes[].last_phase` | 마지막 단계 | `approach`만이면 접근도 못 배운 것. `grasp`→`lift`→`carry`→`place`로 진행될수록 좋음 |
| `episodes[].obj_err` | 큐브–목표 거리 (m) | 성공 시 작음. **주의**: 미파지 상태면 시작 배치 거리(~0.35)에 가깝게 고정될 수 있음 |
| `episodes[].ep_reward` | 에피소드 누적 보상 | 보조 지표. 성공률과 따로 봄 |

권장 절차:

1. 학습 로그에서 `ep_rew_mean` 상승·`explained_variance` 개선 확인  
2. `eval_ppo.py --run-name <이름> --episodes 10`  
3. `eval.json`의 **성공 횟수**와 **phase 분포**로 합격 여부 판단  
4. (선택) 같은 시드로 baseline과 비교

보상이 올라도 성공률이 0이면 “거리만 약간 줄이는” 수준일 수 있다. 면담·보고용 주 숫자는 **평가 성공 횟수/시도**와 실패 시 `last_phase`다.
