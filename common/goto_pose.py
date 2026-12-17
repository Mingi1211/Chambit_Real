#!/usr/bin/env python3
"""팔을 관절 자세로 옮김 (전류 모드에서 arm_node.py가 joint 모드일 때). 김민기 (12/17)

arm_node.py가 받는 토픽(위치 모드 때 팔 JTC가 받던 것과 같은 이름)에 지금 자세 → 목표 자세를 5차 곡선으로 50 Hz 발행.
현대 씨 MoveL이 하는 일을 대신하는 시험용 (오늘 박스 없이 '파지했다고 가정한 자세'로 갈 때).

사용: python3 goto_pose.py --arm l --q 0.5106 0.1599 -0.0832 -1.266 1.7479 -0.0301 -0.8224 --time 6
      python3 goto_pose.py --arm r --preset grasp_sim       (시뮬 파지 자세)
      --grip 0.0 / 1.0 을 주면 그리퍼도 같이 (0 열림, 1 닫힘 쪽)
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from builtin_interfaces.msg import Duration  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

import robot_params as P  # noqa: E402

PRESET = {   # 시뮬 파지 자세 (Chambit_sim gain_design.py Q_GRASP) — 실물 박스 자세는 12/18 다시 정함
    'grasp_sim': {'l': [0.5106, 0.1599, -0.0832, -1.266, 1.7479, -0.0301, -0.8224],
                  'r': [-0.3888, -0.7111, 1.9041, -1.37, -0.3074, 0.6082, -1.5823]},
    'hang': {'l': [0, 0, 0, 0, 0, 0, 0], 'r': [0, 0, 0, 0, 0, 0, 0]},
}
ap = argparse.ArgumentParser()
ap.add_argument('--arm', required=True, choices=['l', 'r'])
ap.add_argument('--q', type=float, nargs=7)
ap.add_argument('--preset', choices=list(PRESET))
ap.add_argument('--time', type=float, default=6.0)
ap.add_argument('--grip', type=float, default=None)
a = ap.parse_args()
target = np.array(a.q if a.q else PRESET[a.preset][a.arm])

rclpy.init()
n = Node('chambit_goto')
cur = {}
n.create_subscription(JointState, '/joint_states', lambda m: cur.update(zip(m.name, m.position)), 10)
topic = f'/leader/joint_trajectory_command_broadcaster_{"left" if a.arm == "l" else "right"}/joint_trajectory'
pub = n.create_publisher(JointTrajectory, topic, 10)
t_end = time.time() + 5
while time.time() < t_end and not all(j in cur for j in P.JOINTS[a.arm]):
    rclpy.spin_once(n, timeout_sec=0.05)
q0 = np.array([cur[j] for j in P.JOINTS[a.arm]])
grip0 = cur.get(P.GRIPPER[a.arm], 0.0)
print(f'{a.arm}팔: {np.round(q0, 3).tolist()} → {target.round(3).tolist()} ({a.time} s)', flush=True)
t0 = time.time()
while True:
    s = min((time.time() - t0) / a.time, 1.0)
    p = s ** 3 * (10 - 15 * s + 6 * s ** 2)
    dp = 30 * s ** 2 * (1 - s) ** 2 / a.time
    names = list(P.JOINTS[a.arm])
    pos = list(q0 + p * (target - q0))
    vel = list(dp * (target - q0))
    if a.grip is not None:
        names.append(P.GRIPPER[a.arm])
        pos.append(grip0 + p * (a.grip - grip0))
        vel.append(0.0)
    pub.publish(JointTrajectory(joint_names=names, points=[JointTrajectoryPoint(
        positions=[float(v) for v in pos], velocities=[float(v) for v in vel], time_from_start=Duration(sec=0, nanosec=20_000_000))]))
    if s >= 1.0:
        break
    time.sleep(0.02)
time.sleep(1.0)
rclpy.spin_once(n, timeout_sec=0.1)
q1 = np.array([cur[j] for j in P.JOINTS[a.arm]])
print(f'도착: 관절 오차 최대 {np.max(np.abs(target - q1)) * 1e3:.1f} mrad (j{int(np.argmax(np.abs(target - q1))) + 1})', flush=True)
rclpy.shutdown()
