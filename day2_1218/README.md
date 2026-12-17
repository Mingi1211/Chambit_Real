# 12/18(금) — 실험 배치 확정 + 직선 주행 운반·내려놓기 (결과 만드는 날)

## 1. 배치 정하기 (아침, 줄자·테이프)
아래 표를 채워서 이 파일에 커밋. 값이 정해지면 `common/robot_params.py`의 `BOX_MASS`, `transport.py`의 `--lift`, `--place_dz`에 반영.

| 항목 | 값 | 정하는 기준 |
|---|---|---|
| 박스 크기 (길이 × 폭 × 높이) | 1250 × 130 × 130 mm | 긴박스 10호 |
| 박스 + 손잡이 무게 | ___ kg | 저울. `BOX_MASS` |
| 손잡이 위치 (박스 끝에서) | 왼 ___ / 오른 ___ mm | 양손 간격 = 파지 자세에서 두 손 간격 |
| 손잡이 높이 (바닥에서) | ___ mm | 파지 자세 손끝 높이(리프트 높이와 같이 정함) |
| 처음 받침대 높이·폭·길이 | ___ / ___ / ___ mm | 박스가 안정적으로 올라가고, 손이 받침대에 안 닿게 |
| 내려놓을 받침대 높이·폭·길이 | ___ / ___ / ___ mm | 처음과 같으면 `--place_dz 0` |
| 두 받침대 중심 사이 거리 (주행 거리) | ___ m | 계획 2 m. `base_move.py --dist` |
| 로봇과 박스 옆면 거리 (접근 전) | 100 mm | 계획서 |
| 두 로봇 마주보는 방향·간격 | ___ | 박스 양쪽, 로봇 앞(+x)이 박스 쪽 |
| 주행 방향 (로봇 기준) | 로봇1 ___, 로봇2 ___ | 마주보면 서로 반대 부호 (예: 로봇1 `--forward 0 1`, 로봇2 `--forward 0 -1`) |
| 리프트 높이 | ___ | 두 로봇 같게 |
| 바닥 표시 | 바퀴 위치 테이프 | 매번 같은 자리에서 시작 |

## 2. 카메라 없이 시뮬처럼 정확히 하려면 필요한 것
| 필요한 것 | 이유 | 방법 |
|---|---|---|
| **바닥 시작 위치 표시** (각 로봇 바퀴 3개) | 박스까지 거리·방향이 매번 같아야 MoveL 목표(고정값)가 맞음 | 테이프로 바퀴 자리 표시, 로봇 앞면을 박스 옆면과 평행하게 |
| **받침대·박스 위치 표시** | 박스가 늘 같은 자리 | 받침대 위에 박스 모서리 표시 |
| **두 로봇 방위(yaw) 맞추기** | 방위가 틀어지면 주행하며 두 로봇 간격이 벌어짐 (= 강성 시험 조건이 바뀜) | 시작 전 두 로봇 앞면을 같은 줄(테이프)에 맞춤 |
| **손잡이 위치 실측값** | 파지 목표 = 손잡이 좌표 (카메라 대신 줄자) | 로봇 base_link 원점에서 손잡이까지 x·y·z를 재서 현대 씨 MoveL 목표에 넣음 |
| **파지 확인** | 시뮬에서 낙하 2회 원인 = 손가락이 손잡이 모서리에 걸림 | 그리퍼 닫힌 각 확인(설계 근처인지) + 눈으로 확인 후 진행 |
| **두 로봇 동시 출발** | 출발 시각이 다르면 그만큼 간격이 벌어짐 | 두 터미널에서 동시에 Enter, 또는 `--start_at` (두 로봇 `date +%s.%N` 차이 확인 후) |
| **바닥 상태** | 바퀴 미끄러짐·문턱이 오도메트리 오차를 만듦 | 평평한 곳, 케이블 정리 |
| **비상정지 2명** | 로봇마다 한 명 | — |

## 3. 운반 (로봇 두 대, 터미널 6개)
| 터미널 | 로봇1 (리더) | 로봇2 (팔로워) |
|---|---|---|
| A, B: bringup | `rrun $ROB1 "ros2 launch ffw_bringup ffw_sg2_follower_ai_current.launch.py ros2_control_type:=ffw_sg2_follower_current"` | `$ROB2`로 같게 |
| C, D: 팔 노드 | `rrun $ROB1 "python3 common/arm_node.py --role leader --scale 1.0 --log /root/chambit_logs/r1_run1.csv"` | `rrun $ROB2 "python3 common/arm_node.py --role follower --scale 1.0 --log /root/chambit_logs/r2_run1.csv"` |
| (현대) 접근·파지 | MoveL → arm_node가 그대로 따라감 | 같음 |
| E, F: 운반 순서 | `rrun $ROB1 "python3 common/transport.py --role leader"` | `rrun $ROB2 "python3 common/transport.py --role follower"` |

순서: E·F에서 1 ~ 3단계를 두 로봇 같이 진행 → 4단계에서 두 로봇 베이스를 **동시에** 출발:
```bash
rrun $ROB1 "python3 common/base_move.py --dist 2.0 --time 10 --forward <로봇1 방향> --log /root/chambit_logs/r1_base1.csv" &
rrun $ROB2 "python3 common/base_move.py --dist 2.0 --time 10 --forward <로봇2 방향> --log /root/chambit_logs/r2_base1.csv"
```
(현대 씨 베이스 코드가 준비되면 그걸로 바꿔도 됨 — 토픽 /cmd_vel 같음)
→ 도착 후 E·F에서 Enter로 5 ~ 7단계 (팔로워 강성 올리기 → 내려놓기 → 놓기).

## 4. 기록·판정
- 영상: 옆에서 1대(박스 들림·내려놓기), 위·뒤에서 1대(팔로워 손)
- 로그: `rget $ROB1 r1_run1.csv` 등 → `python3 day1_1217/check_hold_push.py r1_run1.csv` 로 손 오차 그래프
- 성공 기준 (시뮬과 같게): 박스 안 떨어짐, 받침대 위에 놓임, 놓을 때 낙하 ≤ 10 mm(눈으로), 손잡이에서 그리퍼 안 미끄러짐
- 실패하면 단계·증상·로그 파일 이름을 이 파일 아래에 적기
