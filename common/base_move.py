#!/usr/bin/env python3
"""베이스 이동 — 직선 / 옆 이탈(리더만). 현대 씨 담당이지만 대비용으로 같은 식을 실물용으로 정리. 김민기 (12/17)

시뮬(Chambit_sim base_curve.py)과 같은 지령:
  진행률 s(t) = 5차 곡선 (0 → 1, 시작·끝 속도 0),  t는 0 ~ T
  앞으로 간 거리 = L · s
  옆 이탈 = A · sin²(π s)        ← 반 지점(s = 0.5, 1 m)에서 최대 A, 시작·끝에서 0  (A = 0이면 직선)
  속도 = 위 둘을 시간으로 미분 → 로봇 기준 속도로 /cmd_vel (Twist) 발행, 방위(yaw)는 그대로 (angular.z = 0)
실물 스워브 컨트롤러가 바퀴 방향을 먼저 맞추고 출발함. 오도메트리(/swerve_drive_controller/odom)로 실제 이동 기록.
안전: 오도메트리상 L + 5 cm 넘게 가면 즉시 정지, Ctrl+C면 정지 명령

방향: --forward 는 로봇 기준 진행 방향 (기본 +x = 로봇 앞). 박스 배치(12/18)에 맞춰 정함
      --side 는 옆 이탈 방향 (로봇 기준, 기본 +y = 왼쪽). 리더가 팔로워에서 멀어지는 쪽으로 정할 것

사용 (로봇 컨테이너, 두 로봇 동시에 시작):
  python3 base_move.py --dist 2.0 --time 10 --forward 1 0                          # 직선 (12/18)
  python3 base_move.py --dist 2.0 --time 10 --forward 1 0 --side 0 1 --offset 0.06  # 리더 옆 이탈 6 cm (12/19)
  --start_at <유닉스 시각>: 그 시각까지 기다렸다 출발 (두 로봇 시계가 맞을 때만. 확인: 두 로봇에서 date +%s.%N)
"""
import argparse
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

ap = argparse.ArgumentParser()
ap.add_argument('--dist', type=float, default=2.0, help='진행 거리 L [m]')
ap.add_argument('--time', type=float, default=10.0, help='걸리는 시간 T [s]')
ap.add_argument('--forward', type=float, nargs=2, default=[1.0, 0.0], help='진행 방향 (로봇 기준 x y)')
ap.add_argument('--side', type=float, nargs=2, default=[0.0, 1.0], help='옆 이탈 방향 (로봇 기준 x y)')
ap.add_argument('--offset', type=float, default=0.0, help='옆 이탈 최대 A [m] (0 = 직선)')
ap.add_argument('--start_at', type=float, default=0.0)
ap.add_argument('--log', default='/root/chambit_logs/base.csv')
a = ap.parse_args()


def unit(v):
    n = math.hypot(*v)
    return v[0] / n, v[1] / n


fx, fy = unit(a.forward)
sx, sy = unit(a.side)
rclpy.init()
n = Node('chambit_base_move')
pub = n.create_publisher(Twist, '/cmd_vel', 10)
odom = {}


def on_odom(m):
    p = m.pose.pose.position
    odom.update(x=p.x, y=p.y, t=time.time())


n.create_subscription(Odometry, '/swerve_drive_controller/odom', on_odom, 10)
t_wait = time.time() + 3
while time.time() < t_wait and not odom:
    rclpy.spin_once(n, timeout_sec=0.05)
if not odom:
    print('!! 오도메트리 없음 — /swerve_drive_controller/odom 확인 (그래도 진행하려면 이 줄을 지울 것)', flush=True)
    raise SystemExit(1)
x0, y0 = odom['x'], odom['y']
os.makedirs(os.path.dirname(a.log) or '.', exist_ok=True)
f = open(a.log, 'w')
w = csv.writer(f)
w.writerow(['t', 'vx_cmd', 'vy_cmd', 'odom_x', 'odom_y', 'moved'])


def stop():
    for _ in range(5):
        pub.publish(Twist())
        time.sleep(0.02)


if a.start_at:
    print(f'{a.start_at - time.time():.1f} s 뒤 출발', flush=True)
    while time.time() < a.start_at:
        time.sleep(0.005)
print(f'출발: {a.dist} m / {a.time} s, 옆 이탈 {a.offset} m', flush=True)
t0 = time.time()
try:
    while True:
        t = time.time() - t0
        tau = min(t / a.time, 1.0)
        ds = 30 * tau ** 2 * (1 - tau) ** 2 / a.time              # 진행률 속도 ṡ
        s = tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)
        v_fwd = a.dist * ds
        v_side = a.offset * math.pi * math.sin(2 * math.pi * s) * ds   # d/dt [A sin²(πs)] = A π sin(2πs) ṡ
        cmd = Twist()
        cmd.linear.x = v_fwd * fx + v_side * sx
        cmd.linear.y = v_fwd * fy + v_side * sy
        pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.0)
        moved = math.hypot(odom['x'] - x0, odom['y'] - y0)
        w.writerow([f'{time.time():.3f}', f'{cmd.linear.x:.4f}', f'{cmd.linear.y:.4f}', f'{odom["x"]:.4f}', f'{odom["y"]:.4f}', f'{moved:.4f}'])
        if moved > a.dist + 0.05:
            print('!! 거리 초과 → 정지', flush=True)
            break
        if t > a.time + 0.5:
            break
        time.sleep(0.05)                                            # 20 Hz (컨트롤러 cmd_vel 타임아웃 1 s)
finally:
    stop()
    f.close()
    rclpy.spin_once(n, timeout_sec=0.2)
    print(f'도착: 오도메트리 이동 {math.hypot(odom["x"] - x0, odom["y"] - y0):.3f} m (지령 {a.dist} m), 기록 {a.log}', flush=True)
    rclpy.shutdown()
