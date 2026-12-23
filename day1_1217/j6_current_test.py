#!/usr/bin/env python3
"""모터 하나 전류 모드로 바꿔서 움직이는지 확인 (bringup 끈 상태에서 직접 통신). 김민기 (12/20)

순서: ① 토크 OFF에서 전류 센서 오프셋 i0 → ② 모드 0(전류)·토크 ON 다시 읽어 확인
      → ③ 목표 0으로 1초 (전류·위치) → ④ 목표 전류를 조금씩 올려 움직이는 순간 기록 → 끝나면 토크 OFF, 모드 3 복구
주소: 드라이버 모델 파일 ym070_210_*.model (Operating Mode 33, Torque Enable 512, Goal Current 526,
      Present Current 546, Present Position 552, Error Code 153). 위치 1 tick = 0.000011984 rad
전류 단위는 raw (ym070 a099: 1 raw = 0.04 N·m 공칭). j6 연속 토크 14.6 N·m = 365 raw → 상한 기본 250
사용: python3 j6_current_test.py --id 6 --dir 1      (반대 방향 --dir -1)
"""
import argparse
import time

from dynamixel_sdk import PacketHandler, PortHandler

ap = argparse.ArgumentParser()
ap.add_argument('--id', type=int, default=6)
ap.add_argument('--dir', type=int, default=1, choices=[1, -1])
ap.add_argument('--max', type=int, default=250, help='목표 전류 상한 [raw]')
ap.add_argument('--step', type=int, default=5, help='한 번에 올리는 양 [raw]')
ap.add_argument('--dt', type=float, default=0.3, help='단계마다 기다리는 시간 [s]')
ap.add_argument('--move', type=float, default=0.05, help='이만큼 움직이면 멈춤 [rad]')
a = ap.parse_args()
assert a.max <= 365, '연속 토크(365 raw) 초과 금지'

MODE, TORQUE, GOAL_I, PRES_I, PRES_P, ERR = 33, 512, 526, 546, 552, 153
TICK = 0.000011984224905356572

port = PortHandler('/dev/follower')
pk = PacketHandler(2.0)
if not (port.openPort() and port.setBaudRate(4000000)):
    raise SystemExit('포트 열기 실패 — bringup이 켜져 있으면 끄고 다시')


def s16(v):
    return v - 65536 if v > 32767 else v


def s32(v):
    return v - 4294967296 if v > 2147483647 else v


def rd(addr, n):
    f = {1: pk.read1ByteTxRx, 2: pk.read2ByteTxRx, 4: pk.read4ByteTxRx}[n]
    v, res, err = f(port, a.id, addr)
    if res != 0:
        raise RuntimeError(f'읽기 실패 addr {addr}: {pk.getTxRxResult(res)}')
    return v


def wr(addr, n, v):
    f = {1: pk.write1ByteTxRx, 2: pk.write2ByteTxRx, 4: pk.write4ByteTxRx}[n]
    res, err = f(port, a.id, addr, v & (2 ** (8 * n) - 1))
    if res != 0:
        raise RuntimeError(f'쓰기 실패 addr {addr}: {pk.getTxRxResult(res)}')


def cur():
    return s16(rd(PRES_I, 2))


def pos():
    return s32(rd(PRES_P, 4)) * TICK


def avg_cur(n=20, t=0.5):
    xs = []
    for _ in range(n):
        xs.append(cur())
        time.sleep(t / n)
    return sum(xs) / n


try:
    print(f'처음: mode {rd(MODE, 1)}, torque {rd(TORQUE, 1)}, error {rd(ERR, 1)}, 전류 {cur()} raw')

    # ① 토크 OFF → 센서 오프셋
    wr(TORQUE, 1, 0)
    time.sleep(0.2)
    i0 = avg_cur()
    print(f'① 토크 OFF 전류 평균 i0 = {i0:.1f} raw  (0이 아니면 센서 오프셋)')

    # ② 전류 모드 + 토크 ON, 다시 읽어 확인
    wr(MODE, 1, 0)
    wr(GOAL_I, 2, 0)
    wr(TORQUE, 1, 1)
    time.sleep(0.1)
    m, tq = rd(MODE, 1), rd(TORQUE, 1)
    print(f'② 다시 읽음: mode {m} (0이어야), torque {tq} (1이어야), error {rd(ERR, 1)}')
    if m != 0 or tq != 1:
        raise SystemExit('!! 전류 모드/토크 ON이 안 됨 → 여기서 멈춤')

    # ③ 목표 0으로 1초
    p0 = pos()
    i_avg = avg_cur(20, 1.0)
    print(f'③ 목표 0: 전류 평균 {i_avg:.1f} raw (i0 기준 {i_avg - i0:+.1f}), 위치 변화 {pos() - p0:+.4f} rad')

    # ④ 조금씩 올리기
    p0 = pos()
    goal = 0
    while abs(goal) < a.max:
        goal += a.dir * a.step
        wr(GOAL_I, 2, goal)
        time.sleep(a.dt)
        dp = pos() - p0
        print(f'   목표 {goal:+4d} raw ({goal * 0.04:+5.2f} N·m 공칭)  측정 {cur():+5d} raw  위치 변화 {dp:+.4f} rad', flush=True)
        if abs(dp) > a.move:
            print(f'④ 움직임! 목표 {goal:+d} raw = {goal * 0.04:+.2f} N·m 공칭 에서 {dp:+.3f} rad')
            break
    else:
        print(f'④ 상한 {a.max} raw까지 안 움직임')
finally:
    try:
        wr(GOAL_I, 2, 0)
        wr(TORQUE, 1, 0)
        wr(MODE, 1, 3)
        print(f'끝: 목표 0, 토크 OFF, mode {rd(MODE, 1)} 복구 (팔 받치고 있을 것)')
    except Exception as e:
        print('!! 복구 실패 — 비상정지 후 전원 재시작:', e)
    port.closePort()
