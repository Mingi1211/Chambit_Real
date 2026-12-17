#!/usr/bin/env python3
"""팔 모터 14개 토크 스위치(Torque Enable) 켜기 — 전류 모드 bringup 직후 전류가 안 흐를 때. 김민기 (12/17)

/ffw_follower/set_dxl_data 로 ID 1~7(오른팔), 31~37(왼팔)에 Torque Enable = 1 을 씀 (12/17 j6에서 확인한 방법)
  ※ /dynamixel_hardware_interface/set_dxl_torque 는 바퀴 모터 묶음과 이름이 같아서 안 씀
  ※ 켜는 순간 각 모터가 받고 있던 전류 명령대로 힘을 냄 → 측정 스크립트·arm_node를 끈 상태(명령 0)에서 실행
사용: python3 torque_on.py            (--off 이면 끔)
"""
import argparse

import rclpy
from dynamixel_interfaces.srv import SetDataToDxl
from rclpy.node import Node

ap = argparse.ArgumentParser()
ap.add_argument('--off', action='store_true')
ap.add_argument('--ids', type=int, nargs='+', default=list(range(1, 8)) + list(range(31, 38)))
a = ap.parse_args()

rclpy.init()
n = Node('chambit_torque_on')
cli = n.create_client(SetDataToDxl, '/ffw_follower/set_dxl_data')
if not cli.wait_for_service(timeout_sec=5.0):
    raise SystemExit('/ffw_follower/set_dxl_data 없음 — bringup 확인')
val = 0 if a.off else 1
for i in a.ids:
    f = cli.call_async(SetDataToDxl.Request(id=i, item_name='Torque Enable', item_data=val))
    rclpy.spin_until_future_complete(n, f, timeout_sec=2.0)
    ok = f.result() is not None and f.result().result
    print(f'ID {i:2d}: Torque Enable {val} → {"OK" if ok else "실패"}', flush=True)
rclpy.shutdown()
