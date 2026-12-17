#!/usr/bin/env python3
"""② 마찰 보상 검증 — 관절 하나를 천천히 왕복시키며 보상 없음 / 있음 추종 오차 비교. 김민기 (12/17)

시뮬 발표자료 15번 표(오른팔 j1·j4, 보상 없음 vs 쿨롱+점성)의 실물 버전.
  목표: q_d(t) = q0 + A·sin(2πt/T)   (속도 q̇_d도 같이 계산)
  제어: τ = g(q) + Kp(q_d − q) + Kd(q̇_d − q̇) + τ_마찰       (MR 11.35, 마찰 보상은 MR 11.32의 h̃ 마찰 몫)
        τ_마찰 = b_c·sgn(v) + b_v·v,  v = 목표 속도 q̇_d (멈출 때만 실제 속도)
  보상 없음 → 있음 순서로 같은 궤적 반복, 각각 "이동 중 오차 RMS", "멈춘 뒤 정상상태 오차"를 출력
  정지 마찰 b_s(①에서 잰 값)는 robot_params.FRIC_S — --static 1 이면 출발 순간(|q̇_d| 작고 오차 있을 때) b_s 사용
나머지 관절은 PD + 중력으로 유지. arm_node.py는 끄고 실행.

사용: python3 friction_check.py --arm r --joint 4 --amp 0.2 --period 6 --cycles 2 --out /root/chambit_logs/r_fric_j4.csv
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402

import robot_params as P  # noqa: E402
from arm_io import ArmIO  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--arm', required=True, choices=['l', 'r'])
ap.add_argument('--joint', type=int, required=True, choices=range(1, 8))
ap.add_argument('--amp', type=float, default=0.2, help='왕복 크기 [rad]')
ap.add_argument('--period', type=float, default=6.0, help='한 번 왕복 시간 [s]')
ap.add_argument('--cycles', type=int, default=2)
ap.add_argument('--hold_after', type=float, default=3.0, help='멈춘 뒤 정상상태 오차 재는 시간 [s]')
ap.add_argument('--scale', type=float, default=0.5, help='PD 게인 배율 (전부 같은 값으로 비교)')
ap.add_argument('--static', type=int, default=0, help='1이면 출발 순간 정지 마찰 b_s 사용')
ap.add_argument('--out', default='')
a = ap.parse_args()
k = a.joint - 1

rclpy.init()
n = Node('chambit_friction_check')
io = ArmIO(n, ('r', 'l'))
io.wait_ready()
io.update_model()
hold = {s: io.q_arm(s) for s in ('r', 'l')}
q0 = hold[a.arm][k]
rows = ['t,case,qd,q,dqd,dq,tau']
Kp, Kd = a.scale * np.array(P.KP_JOINT), a.scale * np.array(P.KD_JOINT)


def run(case, comp):
    t0, e_move, e_hold = time.time(), [], []
    T_move = a.period * a.cycles
    while True:
        t = time.time() - t0
        if t > T_move + a.hold_after:
            break
        tm = min(t, T_move)
        qd = q0 + a.amp * math.sin(2 * math.pi * tm / a.period)
        dqd = a.amp * 2 * math.pi / a.period * math.cos(2 * math.pi * tm / a.period) if t < T_move else 0.0
        rclpy.spin_once(n, timeout_sec=0.0)
        io.update_model()
        for s in ('r', 'l'):
            q, dq = io.q_arm(s), io.dq_arm(s)
            target, vtarget = hold[s].copy(), np.zeros(7)
            if s == a.arm:
                target[k], vtarget[k] = qd, dqd
            tau = io.gravity(s) + Kp * (target - q) + Kd * (vtarget - dq)
            if comp and s == a.arm:
                v = dqd if abs(dqd) > P.FRIC_VEL_EPS else dq[k]
                f = P.FRIC_C[s][k] * np.sign(v) * (abs(v) > P.FRIC_VEL_EPS) + P.FRIC_V[s][k] * v
                if a.static and abs(dqd) < 0.05 and abs(qd - q[k]) > 0.01:       # 출발 직전: 정지 마찰로 밀어 줌
                    f = P.FRIC_S[s][k] * np.sign(qd - q[k])
                tau[k] += f
            sent = io.send(s, tau)
            if s == a.arm:
                (e_move if t < T_move else e_hold).append(qd - q[k])
                rows.append(f'{time.time():.4f},{case},{qd:.5f},{q[k]:.5f},{dqd:.4f},{dq[k]:.4f},{sent[k]:.3f}')
        time.sleep(0.01)
    rms = math.sqrt(np.mean(np.square(e_move))) * 1e3
    ss = abs(np.mean(e_hold[-50:])) * 1e3 if e_hold else float('nan')
    print(f'  {case:6s}: 이동 중 오차 RMS {rms:6.1f} mrad, 최대 {np.max(np.abs(e_move)) * 1e3:6.1f} mrad | 멈춘 뒤 정상상태 {ss:5.1f} mrad', flush=True)
    return rms, ss


print(f'{a.arm}팔 j{a.joint}: ±{a.amp} rad, 주기 {a.period} s × {a.cycles}, PD ×{a.scale}', flush=True)
try:
    r0 = run('없음', False)
    r1 = run('보상', True)
    print(f'결과 {a.arm} j{a.joint}: 이동 중 오차 {r0[0]:.1f} → {r1[0]:.1f} mrad, 정상상태 {r0[1]:.1f} → {r1[1]:.1f} mrad', flush=True)
finally:
    hold[a.arm][k] = io.q_arm(a.arm)[k]
    for _ in range(30):                                  # 지금 자세 유지 명령으로 끝냄
        rclpy.spin_once(n, timeout_sec=0.0)
        io.update_model()
        for s in ('r', 'l'):
            io.send(s, io.gravity(s) + Kp * (hold[s] - io.q_arm(s)) - Kd * io.dq_arm(s))
        time.sleep(0.01)
    if a.out:
        os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
        open(a.out, 'w').write('\n'.join(rows) + '\n')
        print('저장:', a.out, flush=True)
    rclpy.shutdown()
