#!/usr/bin/env python3
"""③④ 위치 유지·밀기 시험 결과 확인 — arm_node.py --log 파일로 계산 (내 PC에서). 김민기 (12/17)

③ 위치 유지 (task 모드 켠 뒤 5 s): 손이 켤 때 위치에서 얼마나 벗어났나 → 통과 기준 5 mm 이하 (박스 없이)
④ 밀기: 손을 밀었다 놓은 구간에서 최대 밀린 거리, 놓은 뒤 처음 위치 2 mm 안으로 돌아온 시간, 남은 오차
   남은 오차가 크면 = 정지 마찰이 스프링 힘보다 큼 (MR 11.64: 남는 오차 ≈ 정지 마찰 힘 / K)
⑤ 무게 매달기(선택): 손에 질량 m을 매달았을 때 z 처짐 ≈ m g / K_z (MR 11.64 e = F/K) → 실제 강성 확인

사용: python3 check_hold_push.py r1_task.csv [--arm r] [--hang_mass 1.0 --K_z 837]
출력: 화면 요약 + <파일>.png (손 오차 시간 그래프)
"""
import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('log')
ap.add_argument('--arm', default='r')
ap.add_argument('--hold_time', type=float, default=5.0)
ap.add_argument('--push_mm', type=float, default=10.0, help='이보다 크게 벗어나면 "밀린 구간"으로 봄 [mm]')
ap.add_argument('--hang_mass', type=float, default=0.0)
ap.add_argument('--K_z', type=float, default=837.0)
a = ap.parse_args()

d = np.genfromtxt(a.log, delimiter=',', names=True, dtype=None, encoding=None)
task = d['mode'] == 'task'
if not task.any():
    raise SystemExit('task 모드 기록이 없음')
t = d['t'][task] - d['t'][task][0]
e = np.c_[d[f'{a.arm}_ex'][task], d[f'{a.arm}_ey'][task], d[f'{a.arm}_ez'][task]] * 1e3   # [mm] 목표 − 실제
en = np.linalg.norm(e, axis=1)

h = t <= a.hold_time
print(f'③ 위치 유지 ({a.hold_time:.0f} s): 최대 {en[h].max():.1f} mm (x {np.abs(e[h, 0]).max():.1f}, y {np.abs(e[h, 1]).max():.1f}, '
      f'z {np.abs(e[h, 2]).max():.1f}) → {"통과" if en[h].max() <= 5 else "확인 필요"} (기준 5 mm)')

pushed = en > a.push_mm
if pushed.any():
    i0 = np.argmax(pushed)
    i1 = len(en) - 1 - np.argmax(pushed[::-1])              # 마지막으로 밀려 있던 순간 = 놓은 순간
    after = t > t[i1]
    back = np.where(after & (en < 2.0))[0]
    print(f'④ 밀기: 최대 {en[i0:i1 + 1].max():.1f} mm, 놓은 뒤 2 mm 안으로 {"%.2f s" % (t[back[0]] - t[i1]) if len(back) else "안 돌아옴"}, '
          f'남은 오차 {en[after][-50:].mean() if after.sum() > 50 else float("nan"):.1f} mm')
else:
    print(f'④ 밀기: {a.push_mm} mm 넘게 밀린 구간 없음')
if a.hang_mass > 0:
    print(f'⑤ 매달기 예측 z 처짐 m g / K_z = {a.hang_mass * 9.81 / a.K_z * 1e3:.1f} mm → 그래프 ez에서 매단 전후 차이와 비교')

fig, ax = plt.subplots(figsize=(9, 4))
for i, c in enumerate('xyz'):
    ax.plot(t, e[:, i], label=f'e{c}')
ax.plot(t, en, 'k', lw=1, label='|e|')
ax.axvspan(0, a.hold_time, color='0.92', zorder=0)
ax.set_xlabel('task 모드 켠 뒤 시간 [s] (회색 = 위치 유지 구간)')
ax.set_ylabel('손 목표 − 실제 [mm]')
ax.grid(alpha=0.3)
ax.legend()
fig.tight_layout()
fig.savefig(a.log.rsplit('.', 1)[0] + '.png', dpi=120)
print('그래프:', a.log.rsplit('.', 1)[0] + '.png')
