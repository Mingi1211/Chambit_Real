# 내 PC에서 로봇 다루는 명령 모음. 김민기 (12/17)
#   source ~/Desktop/chambit_real/robot.sh
# 로봇 Wi-Fi에 연결된 상태에서 씀 (연결 중엔 인터넷 없음 → git push는 나중에)
# 비밀번호는 ssh가 물어봄 (이 파일에 적지 말 것)

ROB1=${ROB1:-robotis@192.168.6.2}     # 로봇1 (리더) — 11/8 실측 때 주소. 바뀌면 export ROB1=... 로
ROB2=${ROB2:-robotis@192.168.6.3}     # 로봇2 (팔로워) — 실제 주소로 바꿀 것
CR=/root/chambit_real                 # 컨테이너 안에 코드 복사할 곳 (컨테이너를 새로 만들면 사라짐 → 다시 sync)
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# 코드 복사: 내 PC 저장소 → 로봇 컨테이너 ai_worker 안 /root/chambit_real
sync_code(){ tar -C "$REPO" --exclude=.git --exclude=.vscode --exclude=__pycache__ -cf - . | ssh $1 "docker exec -i ai_worker bash -c 'mkdir -p $CR /root/chambit_logs && tar -C $CR -xf -'" && echo "복사 완료 → $1:$CR"; }
# 컨테이너 안에서 명령 실행 (ROS 환경 포함): rrun $ROB1 "python3 day1_1217/stiction_current.py --arm l --joint 4"
rrun(){ ssh -t $1 "docker exec -it ai_worker bash -ic 'cd $CR && $2'"; }
# 기록 파일 가져오기: rget $ROB1 l_stic_j4.csv  → 지금 폴더에
rget(){ ssh $1 "docker exec ai_worker cat /root/chambit_logs/$2" > "$2" && wc -l "$2"; }
# arm_node에 명령 (토픽 한 번 발행)
mode(){ rrun $1 "ros2 topic pub --once /chambit/mode std_msgs/String \"{data: $2}\""; }                 # joint|task|gravity|hold
offset(){ rrun $1 "ros2 topic pub --once /chambit/offset geometry_msgs/Vector3 \"{x: $2, y: $3, z: $4}\""; }   # 손 목표 이동 [m]
stiff(){ rrun $1 "ros2 topic pub --once /chambit/stiffness geometry_msgs/Vector3 \"{x: $2, y: $3, z: $4}\""; } # [N/m]
box(){ rrun $1 "ros2 topic pub --once /chambit/box_mass std_msgs/Float64 \"{data: $2}\""; }                    # [kg]
fric(){ rrun $1 "ros2 topic pub --once /chambit/fric std_msgs/Bool \"{data: $2}\""; }                          # true|false
state(){ rrun $1 "ros2 topic echo /chambit/arm_state --once"; }
