# This goal is temporarily paused. Please refer to current_project/current_goal.md for the current goal

# SO-ARM-101 Control & Learning Roadmap

## 1. 전체 5단계 개요

| 단계 | 핵심 목표 | 직접 구현 영역 (Overlay) | 재사용 영역 (Underlay) | 통과 기준 (Milestone) |
|---|---|---|---|---|
| **1단계** | **Joint Space 제어 & 정기구학(FK)** | ROS 2 커스텀 노드, 동차 변환 행렬($SE(3)$) / PoE 기반 FK 직접 계산 | `so_arm_description` URDF, `mujoco_ros2_control` | 직접 계산한 End-Effector $(x, y, z)$가 ROS 2 `/tf` 및 MuJoCo 실측값과 오차 1mm 미만 일치 |
| **2단계** | **역기구학(IK) & 야코비안** | 수치해석 IK 솔버(DLS / 야코비안 의사역행렬), 관절 한계 클램핑 | Pinocchio IK 결과(검증 벤치마크), 자가 충돌 체크 구조 | 목표 $(x, y, z)$ 및 직선 경로 입력 시 MuJoCo 팔 수렴 + Pinocchio 결과와 오차 비교 |
| **3단계** | **궤적 생성 & Pick-and-Place** | Cubic / Quintic Spline 다항식 보간, 상태 머신(접근→파지→이동→놓기) | `mujoco_arena:=true` 씬(큐브·트레이), `so_arm_controller` | MuJoCo 테이블 위 큐브를 흔들림 없이 집어 트레이로 이송 성공 |
| **4단계** | **Sim-to-Real 실물 연동** | 실물 저속 안전 프로파일, 관절 오프셋·부호·제어 주기 검증 | `sts_hardware_interface`, `/emergency_stop` 서비스 | 3단계 제어 노드를 코드 수정 없이 실물 SO-ARM-101에서 저속 재현 |
| **5단계** | **RL / IL 학습 제어 통합** | 태스크 보상·종료 조건 설계, 학습 정책 추론 노드와 저수준 제어 결합 | `so_arm_mujoco` (`SoArmEnv` / `SoArmVecEnv`), `ros2_control` | 시뮬레이션 학습 정책을 동일 ROS 2 제어 인터페이스로 실물 배포 |

---

## 2. 단계별 세부 체크리스트

### 1단계: Joint Space 제어 & 정기구학(FK)
- **선수 수학:** 회전 행렬 $SO(3)$, 동차 변환 행렬 $SE(3)$, 연쇄 행렬 곱(또는 Product of Exponentials)
- **ROS 2 인터페이스:** `/joint_states` 구독, `/so_arm_controller/follow_joint_trajectory` 액션 발행
- **구현 목록:**
  - [ ] Overlay 패키지(`so_arm_custom_control`) 생성 및 빌드 확인
  - [ ] Joint Space 목표 각도 이동 노드 작성 (`FollowJointTrajectory` 액션 클라이언트)
  - [ ] URDF 링크·조인트 파라미터 추출 및 행렬 연산 기반 FK 직접 구현
  - [ ] 직접 계산한 FK 좌표와 `/tf` 실측 좌표 비교 검증

### 2단계: 역기구학(IK) & 야코비안
- **선수 수학:** 공간/바디 야코비안 $J(\theta)$, Damped Least Squares(DLS), 특이점(Singularity) 처리
- **구현 목록:**
  - [ ] 현재 관절각 기준 기하학적/수치적 야코비안 계산
  - [ ] 반복 수치해석 IK 솔버 및 관절 한계(Joint Limit) 클램핑 구현
  - [ ] 목표 좌표 $(x, y, z)$ 추종 테스트 및 Pinocchio IK 결과와 오차 비교

### 3단계: 궤적 생성 & Pick-and-Place
- **선수 수학:** 3차(Cubic) / 5차(Quintic) 다항식 보간, 속도·가속도 경계 조건
- **구현 목록:**
  - [ ] 시간-위치-속도 웨이포인트 배열 생성기 구현
  - [ ] `Pre-grasp → Grasp → Lift → Move → Place` 상태 머신 작성
  - [ ] `mujoco_arena:=true` 환경에서 큐브 집기 및 트레이 이동 완료

### 4단계: Sim-to-Real 실물 연동
- **환경 설정:** `compose.yaml` USB 시리얼 디바이스 패스스루(`/dev/ttyACM0` 또는 `/dev/ttySERVO`), `ros2_control_hardware_type:=real`
- **구현 목록:**
  - [ ] 실물 서보 영점, 회전 부호, 최대 속도 제한 검증
  - [ ] `/emergency_stop` 동작 확인 후 3단계 제어 코드 실물 저속 재현

### 5단계: RL / IL 학습 제어 통합
- **선수 수학:** MDP·보상 설계, Action Space(Joint vs Delta Pose), Domain Randomization
- **구현 목록:**
  - [ ] `SoArmVecEnv` 기반 태스크 보상 및 종료 조건 정의
  - [ ] 학습된 정책 추론(10~50Hz) → 보간·안전 필터 → `forward_position_controller` 연동