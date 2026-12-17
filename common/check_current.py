#!/usr/bin/env python3
"""모터가 실제로 받은 전류 확인 — 측정·제어 스크립트를 돌리는 동안 다른 터미널에서 실행. 김민기 (12/17)

1초마다: 모든 모터 오류 값(Error Code, Hardware Error Status 0 아닌 것) + 내가 보낸 effort 명령 | 관절 effort 상태 | 모터 Present Current (dxl) | 관절 각
  /arm_{r,l}_effort_controller/commands : 컨트롤러가 받은 명령 (관절 7개)
  /joint_states effort                 : 드라이버가 관절 상태로 내보낸 값
  /dynamic_joint_states (dxlN)         : 모터 레지스터 Present Current (11월 측정에 쓰던 값, 공칭 N·m 환산)
사용: python3 check_current.py --arm r --joint 6     (Ctrl+C로 끝)
"""
import argparse
import time

import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ap = argparse.ArgumentParser()
ap.add_argument('--arm', default='r', choices=['r', 'l'])
ap.add_argument('--joint', type=int, default=6)
a = ap.parse_args()
k = a.joint - 1
joint = f'arm_{a.arm}_joint{a.joint}'
dxl = f'dxl{(list(range(1, 8)) if a.arm == "r" else list(range(31, 38)))[k]}'
st = {'cmd': None, 'eff': None, 'q': None, 'dyn': {}, 'dyn_all': {}}

rclpy.init()
n = Node('chambit_check_current')
n.create_subscription(Float64MultiArray, f'/arm_{a.arm}_effort_controller/commands',
                      lambda m: st.update(cmd=m.data[k] if len(m.data) > k else None), 10)


def on_js(m):
    if joint in m.name:
        i = m.name.index(joint)
        st['q'] = m.position[i]
        st['eff'] = m.effort[i] if len(m.effort) == len(m.name) else 'effort 없음'


def on_dyn(m):
    for name, iv in zip(m.joint_names, m.interface_values):
        d = dict(zip(iv.interface_names, iv.values))
        st['dyn_all'][name] = d                                   # 모든 모터 (오류 확인용)
        if name in (dxl, joint):
            st['dyn'][name] = d


n.create_subscription(JointState, '/joint_states', on_js, 10)
n.create_subscription(DynamicJointState, '/dynamic_joint_states', on_dyn, 10)
print(f'{joint} = {dxl}. 1초마다 출력 (Ctrl+C로 끝)', flush=True)
first = True
try:
    while True:
        t_end = time.time() + 1.0
        while time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        if first and st['dyn']:
            for name, d in st['dyn'].items():
                print(f'  [{name} 항목] {list(d)}', flush=True)       # 처음 한 번: 어떤 값들이 있는지
            first = False
        errs = {nm: {key: d[key] for key in ('Error Code', 'Hardware Error Status') if key in d}
                for nm, d in st['dyn_all'].items() if nm.startswith('dxl')}
        bad = {nm: e for nm, e in errs.items() if any(v != 0 for v in e.values())}
        print(f'모터 오류: {bad if bad else "없음 (" + str(len(errs)) + "개 모두 0)"}', flush=True)
        pc = st['dyn'].get(dxl, {}).get('Present Current')
        je = st['dyn'].get(joint, {}).get('effort')
        print(f'명령 {st["cmd"]} | joint_states effort {st["eff"]} | {dxl} Present Current {pc} | '
              f'dynamic {joint}/effort {je} | 각 {st["q"]}', flush=True)
except KeyboardInterrupt:
    pass
rclpy.shutdown()
