# chambit_real — AI Worker2 두 대 박스 협동 운반, 실물 구현

참빛설계학기 (김민기, 김현대). 시뮬 결과·코드는 [Mingi1211/Chambit_sim](https://github.com/Mingi1211/Chambit_sim) (브랜치 `mingi/final-1124`).
여기는 **실물**에서 날짜별로 할 일과 코드.

## 목표와 일정 (실물 구현 계획.docx)
| 날짜 | 현대 | 민기 | 폴더 |
|---|---|---|---|
| 12/17(목) | 실험 환경, 접근·파지 | **전류 모드에서 정지 마찰 측정, 마찰 보상 검증, 파지 자세에서 모드 전환 후 자세 유지·밀기** | [day1_1217](day1_1217/README.md) |
| 12/18(금) | 베이스 직선 이동 | 배치 확정, **직선 주행 운반·내려놓기 (결과)** | [day2_1218](day2_1218/README.md) |
| 12/19(토) | 리더 옆 이탈 지령 | **베이스 간격이 벌어질 때 팔로워 강성 검증** | [day3_1219](day3_1219/README.md) |
| 12/20(일) | 리더 조향 ±30° | 시뮬에서 조향 상황 강성 확인 | [day4_1220](day4_1220/README.md) |

**PLAN B**: 12/22(화) 성과보고회 전까지 12/18 내용(직선 운반 실물 완성)이 목표. 옆 이탈·조향 검증은 12/31까지.

## 어떻게 동작하나 (한 장 요약)
```
[bringup: 양팔만 전류 모드]  ← bringup/make_current_bringup.py가 원본을 복사해 만든 새 launch (원본 bringup은 그대로)
        │  관절 effort 명령 → 드라이버가 Goal Current로 (모터 전류 = 토크)
        ▼
[common/arm_node.py: 양팔 토크 계산, 100 Hz]
   joint 모드 (접근·파지):  τ = g(q) + Kp(q_d − q) + Kd(q̇_d − q̇) + 마찰 보상          MR 11.35
       q_d = 현대 씨 MoveL이 보내던 토픽 그대로 받음 → 접근·파지 코드 수정 없이 사용
   task 모드 (파지 후):     τ = Jᵀ(K e + D ė) + g(q) + 영공간 + 박스 무게 + 마찰 보상     MR 11.64 · 11.65
       리더: K = (531, 180, 837) N/m 단단하게 / 팔로워: K = (40, 40, 837) N/m 따라가게
        ▲ /chambit/mode, /chambit/offset(들기·내리기), /chambit/stiffness, /chambit/box_mass
[common/transport.py: 순서]  task 전환·5초 유지 확인 → 무게 보상 → 들기 → (베이스 이동) → 팔로워 강성↑ → 내려놓기 → 놓기
[common/base_move.py: 베이스]  /cmd_vel, 5차 곡선 2 m / 10 s, 리더 옆 이탈 A·sin²(πs) (시뮬과 같은 식)
```
리프트·그리퍼·머리·바퀴는 **위치 모드 그대로** (선배 안내).

## 폴더
| 경로 | 내용 |
|---|---|
| `robot.sh` | 내 PC에서: 코드 복사(`sync_code`), 컨테이너 명령(`rrun`), 기록 가져오기(`rget`), arm_node 명령(`mode`, `offset`, `stiff`, `box`) |
| `bringup/make_current_bringup.py` | 전류 모드 bringup 새 파일 3개 만들기 / `--remove`로 지우기 |
| `common/robot_params.py` | **모든 상수** (토크 상수 비 C, 마찰, 게인, 강성, 박스 무게) — 측정값은 여기만 고침 |
| `common/arm_io.py` | 관절 상태·URDF 받기, 중력·자코비안 계산, 토크 → 모터 명령 |
| `common/arm_node.py` | 양팔 토크 제어 노드 (joint / task / gravity / hold) |
| `common/goto_pose.py` | 관절 자세로 옮기기 (MoveL 대신 시험용) |
| `common/transport.py` | 운반 순서 |
| `common/base_move.py` | 베이스 직선 / 옆 이탈 |
| `day1_1217/stiction_current.py` | 정지 마찰 측정 (관절 하나씩) |
| `day1_1217/friction_check.py` | 마찰 보상 있음/없음 추종 오차 비교 |
| `day1_1217/check_hold_push.py` | 위치 유지·밀기 결과 확인 (내 PC) |

## 쓴 식 (MR)
| 식 | 어디 |
|---|---|
| 마찰 τ_f = b·sgn(q̇) + b_v·q̇, 정지 시 \|τ_f\| ≤ b_s (그림 8.13) | 정지 마찰 측정, 마찰 보상 |
| PD + 중력 τ = g(q) + Kp e + Kd ė (11.35) | joint 모드 |
| 계획 궤적 피드포워드 (11.32)의 마찰 몫 | 마찰 보상 (목표가 움직이면 목표 속도로) |
| 임피던스 F = K e + D ė, τ = Jᵀ F (11.64 · 11.65) | task 모드 |
| 정상상태 e = F/K (11.64) | 물병 매달아 강성 확인, 팔로워 내력 추정 |
| 손잡이 마찰 원뿔 \|f_t\| ≤ μ f_n (12.2.1) | 강성 상·하한 (시뮬 `k_window.py`) |

## 토크 → 모터 명령 (헷갈리기 쉬운 것)
드라이버는 effort 명령을 **공칭** 토크 상수로 전류로 바꿈. 실제 토크는 공칭의 C배(11/10 측정, 0.55 ~ 0.83) → **effort 명령 = 원하는 토크 / C** (`arm_io.send`). j7은 단위가 raw라 C = 0.0055 ~ 0.0063.

## 아직 실물에서 확인 안 된 것 (12/17 오전 기준 — 확인하면 지울 것)
- [ ] 로봇 컨테이너에 Pinocchio가 있는지 (없으면 arm_io가 안 돌아감)
- [ ] 새 bringup에서 팔 14축이 effort / Goal Current 인터페이스만 쓰는지, 드라이버 로그에 Goal Current 간접 주소 등록 성공이 있는지
- [ ] 전류 모드 켜는 순간 팔이 처지는 정도 (팔 받치고 시작)
- [ ] 관절 PD 게인(`KP_JOINT`)·감쇠가 실물 100 Hz에서 떨림 없는지 (`--scale 0.5`부터)
- [ ] URDF 중력이 실물과 맞는지 (11/10: 손목 1.2 ~ 1.7배 차이) — gravity 모드로 확인
- [ ] 현대 씨 MoveL이 `/leader/joint_trajectory_command_broadcaster_*/joint_trajectory`로 보내는지 (다른 토픽이면 arm_node에서 이름만 바꿈)
- [ ] 오도메트리 토픽 `/swerve_drive_controller/odom` 이름
- [ ] 두 번째 로봇 IP (`robot.sh` ROB2)

## 안전
- 비상정지 로봇마다 1명, 전류 모드 처음 켤 때 팔 받치는 사람 1명
- 공용 로봇: 원본 bringup·설정 파일은 고치지 않음 (새 파일만, `--remove`로 정리)
- 컨테이너 안 코드 위치 `/root/chambit_real`, 기록 `/root/chambit_logs`
