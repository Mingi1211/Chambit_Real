# 인수인계 12/17 저녁 — 실물 전류 모드 (Claude → Codex)

## 목표 (12/17)
AI Worker SG2 실물에서 양팔 전류(토크) 제어 → 관절별 정지 마찰 측정 → 마찰 보상 검증 → 파지 자세에서 임피던스 유지·밀기.
전체 계획·코드 구조는 `README.md`, 오늘 순서는 `day1_1217/README.md`, 진행 기록은 Notion `12.17.` 페이지.

## 환경
- 로봇1: `robotis@192.168.6.2` (Wi-Fi `FFW_1043_5G`), 컨테이너 `ai_worker` (`cd ~/ai_worker/docker && ./container.sh enter`), ai_worker 소스 `/root/ros2_ws/src/ai_worker`, Pinocchio 4.1.0 있음
- 터미널 1 컨테이너(bringup), 2 내 PC(`source robot.sh` 후 `sync_code $ROB1`, `rrun $ROB1 "..."`), 3 컨테이너(직접 명령), 4 내 PC(확인 스크립트)
- 사용자는 명령을 직접 입력함 (AI가 터미널을 대신 열지 않음). 단계별로, 짧게, 한국어로 안내
- 코드는 내 PC `~/Desktop/chambit_real` 수정 → `sync_code`로 컨테이너 `/root/chambit_real`에 복사 → `rrun`으로 실행. 기록 `/root/chambit_logs`

## 지금까지 된 것
1. 전류 모드 bringup 새 파일 3개 생성·빌드 (`bringup/make_current_bringup.py`, 원본 안 고침). 선배 안내: 양팔만 전류, 리프트 등 위치
2. 켜는 명령은 값을 **직접 넘겨야** 함: `ros2 launch ffw_bringup ffw_sg2_follower_ai_current.launch.py ros2_control_type:=ffw_sg2_follower_current`
3. 확인됨: `robot_description` 안 `Operating Mode">0` **14개** (팔 모터 14개 전류 모드 설정 반영) — 셀 때 `grep -o ... | wc -l` (grep -c는 줄 수라 틀림)
4. `arm_{l,r}_effort_controller`, `gripper_{l,r}_controller` active, `/arm_r_effort_controller/commands` 발행 1 · 구독 1, `arm_r_joint6/effort [claimed]`
5. 팔 모터 토크 켜기: `rrun $ROB1 "python3 common/torque_on.py"` (`/ffw_follower/set_dxl_data`로 ID 1~7, 31~37 `Torque Enable` 1) → 14개 OK
6. 모터 데이터시트 연속 토크 `common/robot_params.py` `TAU_CONT` (YM080 26.0, YM070 14.6, PH42 5.1 N·m) — 정지 마찰 램프 상한

## 지금 막힌 것 (원인 미확정)
전류 모드·토크 ON인데 **j6에 effort 명령 +12 N·m를 줘도 `dxl6 Present Current` = 정확히 0.0, 관절 각도가 끝자리까지 완전히 고정**(0.00011984224905356572 = 엔코더 10칸). 손으로 j6은 잘 돌아감(흐물).
가설: bringup 때 드라이버가 모터 indirect address에 읽기·쓰기 항목을 등록하는데, Goal Current 쓰기 항목을 추가하면서 등록이 실패 → 읽기·쓰기가 실제로 안 됨 (bringup·컨트롤러는 정상처럼 보임).

### 바로 할 확인 (사용자에게 요청한 상태)
1. 확인 스크립트(`rrun $ROB1 "python3 common/check_current.py --arm r --joint 6"`)를 켠 채 j6을 손으로 돌려 **`각` 값이 바뀌는지**
   - 바뀜 → 읽기 정상, 전류 쓰기만 문제
   - 안 바뀜 → 팔 모터 읽기·쓰기 통신 설정 실패가 근본 원인
2. 최근 bringup 기록에서 통신 설정 오류:
   `grep -h -i "indirect\|syncwrite\|bulkwrite\|syncread\|bulkread\|handler\|fail\|cannot" $(ls -td ~/.ros/log/*/ | head -1)*.log | head -30`
   (`Add Indirect Address Write Item : [Goal Current]` 있어야 정상)
   주의: `grep -rh ~/.ros/log/ | tail -1`은 폴더 이름 순이라 최신이 아님 → `ls -td ... | head -1`로 최신 폴더만

### 참고 (드라이버 소스: ~/ros2_ws/src/utils/dynamixel_hardware_interface, 로컬 PC)
- 운전 중 모드 변경 없음, 모드는 xacro `Operating Mode`로 켤 때만 (`InitItem` 로그)
- effort → Goal Current (`dxl_to_ros2_cmd_map`), 단위는 모델 파일 (ym070 0.04, ym080 0.0769 N m/raw, ph42 raw)
- `get_dxl_data` 서비스는 항상 Timeout (read() 안 spin_some에서 콜백이 ReadItemBuf를 기다림 → 교착) → 쓰기(`set_dxl_data`)만 사용
- `dxl_state` 토픽 `torque_state`는 이 버전에서 갱신 안 되는 값(항상 false) → 믿지 말 것
- `/dynamixel_hardware_interface/set_dxl_torque`는 팔 묶음과 바퀴(ffw_base) 묶음이 같은 이름 → 쓰지 말 것
- 쓰기 경로: `SetDxlWriteItems` → `checkWriteType`(SYNC/BULK) → `SetSync/BulkWriteItemAndHandler`(indirect 등록) → `SetDxlValueToSync/BulkWrite`
- `ffw_robot_manager`: 모터 오류 감지 시 LED 빨강, `disable_torque_on_error`면 전체 토크 OFF (현재 모터 오류 없음)

## 해결 뒤 할 일 (day1_1217/README.md 3 ~ 5단계)
- 정지 마찰: `rrun $ROB1 "python3 day1_1217/stiction_current.py --arm r --joint 6 --trials 2 --out /root/chambit_logs/r_stic_j6.csv"` (램프 상한 = 연속 토크, 움직이는 순간 자동 기록, `결과 ... b_s` → `robot_params.FRIC_S`). 순서 j6 → j7 → j5 → j4 → j3 → j1, 오른팔 → 왼팔. j2는 늘어뜨린 자세에서 한계(0)라 나중에
- 마찰 보상 검증 `friction_check.py`, 중력 방향 확인 `arm_node.py --mode gravity` (`--g_scale`), 자세 유지 `--mode joint --scale 0.5`, 파지 자세 `goto_pose.py --preset grasp_sim` → `mode $ROB1 task` → 5초 유지·밀기 (`check_hold_push.py`)

## 지킬 것
- 근거는 Modern Robotics 식만. 교수님 지시: 이해 못 할 AI식 복잡한 코드 금지 → 단순하게, 주석에 식
- 원본 bringup·ai_worker 설정 파일 수정 금지 (새 파일만)
- 로봇 비밀번호를 저장소·문서에 쓰지 말 것
- 토크는 연속 토크(`TAU_CONT`) 초과 금지. 이상 움직임·빨간 LED면 즉시 멈추고 다시 실행하지 말 것
- 일정: 12/18 직선 운반(배치 확정), 12/19 옆 이탈, 12/22(화) 성과보고회 — PLAN B는 12/18까지(직선 운반 실물 완성)
