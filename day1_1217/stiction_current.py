#!/usr/bin/env python3
"""① 정지 마찰(출발 문턱) 측정 — 전류 모드 bringup에서 관절 하나씩. 김민기 (12/17)

원리 (MR 8.9.4 그림 8.13(b): 멈춰 있을 때 마찰은 −b_s ~ +b_s 사이 아무 값이나 됨)
  재는 관절에만 τ = g(q) + 램프를 주고 천천히 키움 → 관절이 움직이기 시작하는 순간의 토크 τ₊
  반대 방향으로도 똑같이 → τ₋
  정지 마찰 b_s = (τ₊ − τ₋) / 2      ← 중력 계산 오차는 양쪽에 똑같이 들어가서 빼면 없어짐
  (τ₊ + τ₋) / 2 = 중력 계산 오차 (참고용, 0에 가까우면 URDF 중력이 잘 맞는 것)
  나머지 관절(양팔 모두)은 관절 PD + 중력으로 지금 자세 유지

안전: 출발(0.005 rad 이동)하면 바로 램프를 0으로, 램프 최대 = 모터 연속 토크(데이터시트), 누적 0.2 rad 넘으면 중단
주의: arm_node.py가 켜져 있으면 끄고 실행 (두 프로그램이 같은 팔에 명령하면 안 됨)

사용: python3 stiction_current.py --arm l --joint 4 --trials 3 --out /root/chambit_logs/l_stic_j4.csv
결과: 화면 마지막 줄 "결과 l j4: b_s = ..." → common/robot_params.py FRIC_S에 적기
램프는 쿨롱 마찰(11/17) 크기까지 --ramp_time 초에 올라가는 속도로 계속 올라감 (j6: 초당 0.76 N·m → 14.6 N·m까지 약 19 s)
"""
import argparse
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
ap.add_argument('--trials', type=int, default=3)
ap.add_argument('--ramp_time', type=float, default=4.0, help='쿨롱 마찰 크기까지 올라가는 시간 [s]')
ap.add_argument('--tau_limit', type=float, default=0.0, help='램프 상한 [N·m] (0 = 그 관절 모터 연속 토크까지). 연속 토크 초과 불가')
ap.add_argument('--onset', type=float, default=0.005, help='출발 판정 이동량 [rad]')
ap.add_argument('--scale', type=float, default=0.5, help='다른 관절 유지 PD 게인 배율')
ap.add_argument('--out', default='')
a = ap.parse_args()
k = a.joint - 1

rclpy.init()
n = Node('chambit_stiction')
io = ArmIO(n, ('r', 'l'))
io.wait_ready()
io.update_model()
hold = {s: io.q_arm(s) for s in ('r', 'l')}           # 지금 자세 유지
fc = P.FRIC_C[a.arm][k]
rate = fc / a.ramp_time                               # 램프 속도 [N·m/s]
# 상한 = 그 관절 모터 연속 토크 (데이터시트, robot_params.TAU_CONT) — 움직일 때까지 계속 올리되 이 값은 안 넘음
#        --tau_limit 을 주면 그 값까지만 (연속 토크보다 작을 때만)
ramp_max = P.TAU_CONT[k]
if a.tau_limit > 0:
    if a.tau_limit > P.TAU_CONT[k]:
        raise SystemExit(f'!! --tau_limit {a.tau_limit} N·m > 모터 연속 토크 {P.TAU_CONT[k]} N·m (데이터시트) — 넘길 수 없음')
    ramp_max = a.tau_limit
lim = list(P.TAU_MAX)
lim[k] = ramp_max                                     # 재는 관절만 상한을 바꿈 (나머지 관절은 평소 상한 그대로)
rows = ['t,q,dq,ramp,tau_cmd,tau_meas,onset']
last_print = [0.0]
mark = [0]


def tick(ramp):
    """한 주기: 재는 관절은 중력 + 램프만, 나머지는 PD로 유지"""
    rclpy.spin_once(n, timeout_sec=0.0)
    io.update_model()
    for s in ('r', 'l'):
        q, dq = io.q_arm(s), io.dq_arm(s)
        tau = io.gravity(s) + a.scale * (np.array(P.KP_JOINT) * (hold[s] - q) - np.array(P.KD_JOINT) * dq)
        if s == a.arm:
            tau[k] = io.gravity(s)[k] + ramp
        sent = io.send(s, tau, lim if s == a.arm else None)
        if s == a.arm:
            tm = io.tau_meas(s)[k]
            rows.append(f'{time.time():.4f},{q[k]:.5f},{dq[k]:.5f},{ramp:.3f},{sent[k]:.3f},{tm:.3f},{mark[0]}')
            mark[0] = 0
            if time.time() - last_print[0] > 1.0:                # 1초마다: 명령 토크 vs 모터가 보고한 토크
                last_print[0] = time.time()
                print(f'    명령 {sent[k]:+6.2f} N·m | 모터 보고 {tm:+6.2f} N·m | 각 {q[k]:+.4f} rad', flush=True)
    time.sleep(0.01)


def settle(sec):
    t = time.time() + sec
    while time.time() < t:
        tick(0.0)


print(f'{a.arm}팔 j{a.joint}: 쿨롱 마찰(11/17) {fc:.2f} N·m, 램프 {rate:.2f} N·m/s, 최대 ±{ramp_max:.1f} N·m (관절 상한 {lim[k]:.1f})', flush=True)
res = {+1: [], -1: []}
q_start = io.q_arm(a.arm)[k]
try:
    settle(1.0)
    for tr in range(a.trials):
        for sgn in (+1, -1):
            q0, t0 = io.q_arm(a.arm)[k], time.time()
            while True:
                ramp = sgn * rate * (time.time() - t0)
                if abs(ramp) > ramp_max:
                    print(f'  시행{tr + 1} {"+" if sgn > 0 else "−"}: {ramp_max:.1f} N·m까지 안 움직임', flush=True)
                    break
                tick(ramp)
                if abs(io.q_arm(a.arm)[k] - q0) > a.onset:
                    res[sgn].append(ramp)
                    mark[0] = sgn
                    print(f'  시행{tr + 1} {"+" if sgn > 0 else "−"}: 출발 램프 {ramp:+.2f} N·m', flush=True)
                    break
                if abs(io.q_arm(a.arm)[k] - q_start) > 0.2:
                    raise RuntimeError('누적 0.2 rad 넘게 움직임 — 중단')
            hold[a.arm][k] = io.q_arm(a.arm)[k]        # 움직인 자리에서 다시 유지
            settle(1.5)
finally:
    for _ in range(20):
        tick(0.0)                                     # 램프 없이 유지 명령으로 끝냄 (arm_node 다시 켜기 전까지 유지)
    if a.out:
        os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
        open(a.out, 'w').write('\n'.join(rows) + '\n')
        print('저장:', a.out, flush=True)

if res[+1] and res[-1]:
    tp, tn = np.mean(res[+1]), np.mean(res[-1])
    print(f'결과 {a.arm} j{a.joint}: b_s = (τ₊ − τ₋)/2 = {(tp - tn) / 2:.2f} N·m  (쿨롱 {fc:.2f}) | '
          f'중력 계산 오차 (τ₊ + τ₋)/2 = {(tp + tn) / 2:+.2f} N·m | τ₊ {np.round(res[+1], 2).tolist()} τ₋ {np.round(res[-1], 2).tolist()}', flush=True)
else:
    print(f'결과 {a.arm} j{a.joint}: 연속 토크 {ramp_max:.1f} N·m까지 올려도 한쪽 방향이 출발 안 함 → 명령이 모터에 가는지(Present Current) 확인', flush=True)
rclpy.shutdown()
