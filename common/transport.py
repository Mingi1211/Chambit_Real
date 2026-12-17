#!/usr/bin/env python3
"""운반 순서 (로봇 한 대 안에서, arm_node.py가 켜져 있고 파지까지 끝난 상태에서 시작). 김민기 (12/17)

시뮬 transport_scenario.py와 같은 순서, 실물용으로 단순화:
  1. task 모드(손끝 임피던스)로 전환 → 5초 동안 손 오차가 --hold_mm 이하인지 확인 (넘으면 멈춤)
  2. 박스 무게 보상 켬 (손 4개가 나눠 듦 → 손 하나 m/4)
  3. 들기: 손 목표 z + --lift
  4. 베이스 이동 기다림: Enter를 누르면(또는 --base 로 이 스크립트가 직접) base_move.py 실행
     → 오도메트리가 멈추면 다음 단계
  5. 팔로워만: 강성을 리더 값으로 올림 (주행 중 밀린 손을 제자리로 — 시뮬에서 끌림 110 mm → 2 mm로 고친 방법)
  6. 내려놓기: 받침대 1 cm 위까지 → 마지막 1 cm
  7. 박스 무게 보상 끔 (무게를 받침대로 넘김) → 그리퍼 열기 → joint 모드(지금 자세 유지)
각 단계에서 Enter 대기(--step 1, 기본) → 이상하면 Ctrl+C. 익숙해지면 --step 0

사용 (로봇 컨테이너):
  python3 transport.py --role leader   --lift 0.05 --place_dz 0.0
  python3 transport.py --role follower --lift 0.05 --place_dz 0.0
  --place_dz: 내려놓는 받침대 높이 − 처음 받침대 높이 [m] (같으면 0)
"""
import argparse
import os
import re
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy  # noqa: E402
from builtin_interfaces.msg import Duration  # noqa: E402
from geometry_msgs.msg import Vector3  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Float64, String  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

import robot_params as P  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--role', required=True, choices=['leader', 'follower'])
ap.add_argument('--box_mass', type=float, default=P.BOX_MASS)
ap.add_argument('--lift', type=float, default=0.05, help='들어 올리는 높이 [m]')
ap.add_argument('--place_dz', type=float, default=0.0)
ap.add_argument('--hold_mm', type=float, default=10.0, help='5초 유지 통과 기준 [mm] (박스 들고)')
ap.add_argument('--move_time', type=float, default=3.0, help='arm_node --move_time과 같게')
ap.add_argument('--grip_open', type=float, default=0.0, help='그리퍼 연 위치 (현대 씨 값으로)')
ap.add_argument('--base', default='', help='이 스크립트가 직접 베이스를 움직일 때 base_move.py 인자 (예: "--dist 2 --time 10 --forward 1 0")')
ap.add_argument('--step', type=int, default=1)
a = ap.parse_args()

rclpy.init()
n = Node('chambit_transport')
pub_mode = n.create_publisher(String, '/chambit/mode', 10)
pub_off = n.create_publisher(Vector3, '/chambit/offset', 10)
pub_K = n.create_publisher(Vector3, '/chambit/stiffness', 10)
pub_box = n.create_publisher(Float64, '/chambit/box_mass', 10)
pub_grip = {s: n.create_publisher(JointTrajectory, f'/gripper_{s}_controller/joint_trajectory', 10) for s in P.ARMS}
last = {'state': ''}
n.create_subscription(String, '/chambit/arm_state', lambda m: last.update(state=m.data), 10)


def spin(sec):
    t = time.time() + sec
    while time.time() < t:
        rclpy.spin_once(n, timeout_sec=0.02)


def err_mm():
    m = re.search(r'err_mm=([\d.,]+)', last['state'])
    return max(float(v) for v in m.group(1).split(',')) if m else float('nan')


def step(msg):
    print(f'\n▶ {msg}', flush=True)
    if a.step:
        input('   Enter = 진행, Ctrl+C = 중단 ')


def offset(z):
    pub_off.publish(Vector3(x=0.0, y=0.0, z=float(z)))
    spin(a.move_time + 1.0)


spin(1.0)
step('1. task 모드(손끝 임피던스)로 전환 후 5초 유지 확인')
pub_mode.publish(String(data='task'))
spin(0.5)
worst = 0.0
t_end = time.time() + 5.0
while time.time() < t_end:
    spin(0.2)
    worst = max(worst, err_mm() if err_mm() == err_mm() else 0.0)
print(f'   5초 동안 손 오차 최대 {worst:.1f} mm (기준 {a.hold_mm} mm)', flush=True)
if worst > a.hold_mm:
    pub_mode.publish(String(data='hold'))
    raise SystemExit('!! 유지 실패 → hold. 박스·파지 상태 확인')

step(f'2. 박스 무게 보상 {a.box_mass} kg (손 하나 {a.box_mass / 4:.2f} kg)')
pub_box.publish(Float64(data=a.box_mass))
spin(1.0)

step(f'3. 들기 +{a.lift * 100:.0f} cm')
offset(a.lift)

if a.base:
    step(f'4. 베이스 이동 (base_move.py {a.base})')
    subprocess.run(f'python3 {os.path.dirname(os.path.abspath(__file__))}/base_move.py {a.base}', shell=True, check=False)
else:
    step('4. 베이스 이동: 다른 터미널에서 두 로봇 base_move.py 실행 → 멈추면 Enter')
    if not a.step:
        input('   베이스 도착하면 Enter ')
print(f'   주행 중·후 손 오차 {err_mm():.1f} mm', flush=True)

if a.role == 'follower':
    step(f'5. 팔로워 강성 → 리더 값 {P.K_LEADER} (밀린 손을 제자리로)')
    pub_K.publish(Vector3(x=P.K_LEADER[0], y=P.K_LEADER[1], z=P.K_LEADER[2]))
    spin(4.0)

step(f'6. 내려놓기: 받침대 1 cm 위까지 (z {a.place_dz + 0.01:+.3f} m)')
offset(a.place_dz + 0.01)
step('   마지막 1 cm')
offset(a.place_dz)

step('7. 무게 보상 끔 (받침대로 무게 넘김)')
for m in (a.box_mass * 0.5, 0.0):                                # 두 번에 나눠 줄임
    pub_box.publish(Float64(data=m))
    spin(1.0)
step('   그리퍼 열기')
for s in P.ARMS:
    pub_grip[s].publish(JointTrajectory(joint_names=[P.GRIPPER[s]], points=[JointTrajectoryPoint(
        positions=[a.grip_open], time_from_start=Duration(sec=2))]))
spin(2.5)
pub_mode.publish(String(data='joint'))
spin(0.5)
print('\n완료: joint 모드(지금 자세 유지). 팔 빼기는 현대 씨 MoveL 또는 goto_pose.py', flush=True)
rclpy.shutdown()
