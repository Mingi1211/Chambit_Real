# 12/17(목) — 박스 없이 할 수 있는 것 전부: 전류 모드 → 정지 마찰 → 마찰 보상 검증 → 위치 유지 → 밀기

목표: 박스가 오기 전에 **파지 자세에서 전류(토크) 제어로 팔이 버티고, 밀면 밀렸다가 돌아오는 것**까지 확인.
로봇 한 대로 먼저 하고, 되면 두 번째 로봇은 0 ~ 1단계만 반복(같은 기종이라 상수는 같다고 보고, 다르면 따로 적음).

준비물: 로봇 Wi-Fi, 비상정지 버튼 담당 1명, 팔 받쳐 줄 사람 1명, 1 kg 정도 물병 + 끈(강성 확인용, 선택)

---

## 0단계. 접속·코드 복사 (내 PC)
```bash
source ~/Desktop/chambit_real/robot.sh
ssh $ROB1 "docker exec ai_worker bash -ic 'python3 -c \"import pinocchio; print(pinocchio.__version__)\"'"   # Pinocchio 있는지 (없으면 바로 알려줄 것)
ssh $ROB1 "docker exec ai_worker bash -ic 'ls -d /root/*/src/ai_worker'"                                   # ai_worker 소스 위치 확인
sync_code $ROB1
```

## 1단계. 전류 모드 bringup 만들기 (처음 한 번, 컨테이너 안)
원본 bringup 파일은 그대로 두고 **새 파일 3개**를 만듦 (`bringup/make_current_bringup.py` 머리 주석 참고). 양팔만 전류, 리프트·그리퍼·머리·바퀴는 위치.
```bash
rrun $ROB1 "python3 bringup/make_current_bringup.py --src /root/ros2_ws/src/ai_worker"     # 경로는 0단계에서 확인한 것
rrun $ROB1 "cd /root/ros2_ws && colcon build --packages-select ffw_description ffw_bringup"
```
되돌리기: `--remove` 로 새 파일 삭제 후 다시 빌드 (원본 bringup은 그대로라 기존 실행에 영향 없음).

## 2단계. 전류 모드로 켜고 자세 유지 확인
⚠️ 켜는 순간 팔 토크 = 0 → **팔이 중력으로 내려감**. 팔을 늘어뜨린 자세로 두고, 한 명이 받친 채로 시작.
터미널 A (bringup):
```bash
rrun $ROB1 "ros2 launch ffw_bringup ffw_sg2_follower_ai_current.launch.py ros2_control_type:=ffw_sg2_follower_current"
```
터미널 B (팔 제어 노드, bringup 뜨자마자):
```bash
rrun $ROB1 "python3 common/arm_node.py --mode gravity --fric 0 --log /root/chambit_logs/r1_gravity.csv"
```
- **중력만 확인 (gravity)**: 팔을 손으로 옮겨 놓으면 그 자리에 대략 떠 있어야 함. 계속 내려가면 = 중력 토크가 모자람(URDF 무게 또는 C가 안 맞음) → 그 관절 기록.
- 확인되면 Ctrl+C → `--mode joint --scale 0.5` 로 다시 켜서 **지금 자세 유지** 확인 (손으로 살짝 밀면 돌아옴).
- 확인 명령: `rrun $ROB1 "ros2 control list_controllers"` → `arm_l_effort_controller`, `arm_r_effort_controller`, `gripper_*_controller` active

## 3단계. 정지 마찰 측정 (관절 하나씩, 관절당 약 40초)
arm_node는 끄고(Ctrl+C) 실행. 팔은 측정 스크립트가 PD로 유지.
```bash
rrun $ROB1 "python3 day1_1217/stiction_current.py --arm r --joint 4 --trials 3 --out /root/chambit_logs/r_stic_j4.csv"
```
- 순서 추천: 가벼운 손목부터 j6 → j7 → j5 → j4 → j3 → j1 → j2, 오른팔·왼팔
- 결과 줄 `b_s = ... N·m` 를 `common/robot_params.py`의 `FRIC_S`에 적고 다시 `sync_code`
- 한쪽 방향이 안 움직이면 `--tau_max_ratio 3`
- 시간 없으면 **베이스 운반에 중요한 관절만**: j1, j2, j4 (손 x·y 방향을 주로 만드는 관절)

## 4단계. 마찰 보상 검증 (관절당 약 30초)
```bash
rrun $ROB1 "python3 day1_1217/friction_check.py --arm r --joint 4 --amp 0.2 --period 6 --out /root/chambit_logs/r_fric_j4.csv"
```
- 화면: `이동 중 오차 RMS 없음 → 보상` 비교. 시뮬(오른팔 j4 37.0 → 4.6 mrad)처럼 **크게 줄면 통과**
- 정지 마찰까지 쓰는 버전: `--static 1` (출발 순간 b_s로 밀어 줌) → 정상상태 오차가 더 줄면 3단계 값이 맞는 것
- 보상 넣었는데 관절이 혼자 움직이거나 떨리면 = 마찰 값이 실제보다 큼 → 그 관절 값 0.7배로 줄여 다시

## 5단계. 파지 자세에서 전류(임피던스) 모드 유지 — 오늘의 핵심
터미널 B:
```bash
rrun $ROB1 "python3 common/arm_node.py --mode joint --scale 0.5 --role leader --log /root/chambit_logs/r1_task.csv"
```
터미널 C:
```bash
rrun $ROB1 "python3 common/goto_pose.py --arm r --preset grasp_sim --time 6"    # 실물 파지 자세는 내일 정함 (오늘은 시뮬 자세)
rrun $ROB1 "python3 common/goto_pose.py --arm l --preset grasp_sim --time 6"
mode $ROB1 task          # 손끝 임피던스로 전환 (이 순간 손 위치 = 목표)
```
- **5초 유지**: 그대로 둠 → 손이 안 움직여야 함
- **밀기**: 손끝을 x·y·z로 1 ~ 2 cm 밀었다 놓기 → 밀렸다가 돌아오는지
- **강성 확인(선택)**: 손에 1 kg 물병 매달기 → z 처짐 ≈ 9.81 / 837 = 12 mm (리더 K_z)
- 팔로워 강성도: `stiff $ROB1 40 40 837` → 같은 밀기 (x·y로 훨씬 쉽게 밀려야 함)
- 끝: `mode $ROB1 joint` → `goto_pose.py --preset hang`

결과 확인 (내 PC):
```bash
rget $ROB1 r1_task.csv && python3 ~/Desktop/chambit_real/day1_1217/check_hold_push.py r1_task.csv --arm r --hang_mass 1.0
```
**통과 기준**: 5초 동안 손 이동 ≤ 5 mm, 밀고 놓으면 2 mm 안으로 돌아옴(정지 마찰 때문에 조금 남는 건 기록), 떨림 없음

## 문제 생기면
| 증상 | 할 일 |
|---|---|
| 켜자마자 팔이 떨림 | 즉시 비상정지. `--scale 0.3`, `--fric 0`으로 다시 |
| task 모드에서 손목이 떨림 | `common/robot_params.py` `K_ROT` 5 → 2 |
| 한 관절만 계속 처짐 | 그 관절 중력이 모자람 → 기록 후 `C` 값 확인 (11/10 측정값) |
| "오차가 너무 큼 → hold" | 자동 안전 정지. 원인(밀기 너무 셈, 게인 낮음) 확인 후 `mode ... task` 다시 |
| 컨트롤러 안 뜸 | `ros2 control list_controllers`, bringup 로그에서 `arm_l_effort_controller` 오류 확인 |
