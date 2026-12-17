#!/usr/bin/env python3
"""실물 양팔 토크 제어 노드 (전류 모드 bringup 전용). 김민기 (12/17)

모드 (토픽 /chambit/mode 로 바꿈, std_msgs/String)
  joint   : 관절 목표 따라가기.  τ = g(q) + Kp(q_d − q) + Kd(q̇_d − q̇) + τ_마찰        (MR 11.35 PD + 중력)
            목표 = 현대 씨 MoveL(Cyclo)이 보내던 토픽 /leader/joint_trajectory_command_broadcaster_{left,right}/joint_trajectory
                   (위치 모드 때 팔 JTC가 받던 토픽 그대로 → 접근·파지 코드 수정 없이 사용)
            목표가 안 오면 켤 때 자세를 유지.  그리퍼 값이 같이 오면 /gripper_{l,r}_controller 로 넘김
  task    : 손끝 임피던스 (파지 후).  F = K e + D ė,  τ = Jᵀ F + g(q) + τ_영공간 + τ_박스무게 + τ_마찰   (MR 11.64 · 11.65)
            켜는 순간 손 위치·자세가 목표 → 오차 0에서 시작 (튀지 않음)
            손 목표 이동: /chambit/offset (Vector3, base_link [m]) — 켤 때 위치 + offset 으로 move_time 동안 부드럽게(5차)
            강성: /chambit/stiffness (Vector3 [N/m]),  박스 무게: /chambit/box_mass (Float64 [kg], 손 4개가 나눠 듦)
  gravity : τ = g(q) + τ_마찰(측정 속도) 만 → 손으로 밀면 밀린 채로 있음 (중력 보상 확인용)
  hold    : 지금 관절 위치를 목표로 joint 모드 (안전 정지에 씀)

안전: 관절 위치 오차 > 0.5 rad 또는 손 오차 > 0.15 m 가 0.2 s 넘으면 hold로 바꿈, 토크는 robot_params.TAU_MAX로 자름
      노드를 끄면 마지막에 중력 토크를 보내 두고 끝냄 (컨트롤러가 마지막 명령을 유지 → 팔이 대체로 떠 있음. 그래도 사람이 받칠 것)
기록: --log 파일 (CSV, 10 ms마다): 시간, 모드, 팔별 손 위치·목표·관절 토크

사용 (로봇 컨테이너): python3 arm_node.py --role leader --scale 0.5 --log /root/chambit_logs/r1_hold.csv
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np  # noqa: E402
import pinocchio as pin  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Vector3  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Bool, Float64, String  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

import robot_params as P  # noqa: E402
from arm_io import ArmIO  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--arms', nargs='+', default=['r', 'l'])
ap.add_argument('--role', default='leader', choices=['leader', 'follower'], help='task 모드 강성: 리더 / 팔로워')
ap.add_argument('--mode', default='joint', choices=['joint', 'gravity'], help='켤 때 모드')
ap.add_argument('--scale', type=float, default=0.5, help='관절 PD 게인 배율 (처음 0.5 → 확인 후 1.0)')
ap.add_argument('--fric', type=int, default=1, help='마찰 보상 1 켬 / 0 끔')
ap.add_argument('--g_scale', type=float, default=1.0, help='중력 토크 배율 (부호 확인용: 1 그대로, 0 끔, -1 반대)')
ap.add_argument('--move_time', type=float, default=3.0, help='task 손 목표 이동 시간 [s]')
ap.add_argument('--log', default='')
ap.add_argument('--rate', type=float, default=100.0)
a, _ = ap.parse_known_args()
G = 9.81


def quintic(s):
    """0→1 부드러운 진행률과 그 미분 (시작·끝 속도·가속도 0)"""
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s ** 2), 30 * s ** 2 * (1 - s) ** 2


class ArmNode(Node):
    def __init__(self):
        super().__init__('chambit_arm')
        self.io = ArmIO(self, a.arms)
        self.mode = a.mode
        self.fric_on = bool(a.fric)
        self.K = np.array(P.K_LEADER if a.role == 'leader' else P.K_FOLLOWER, float)
        self.box_mass = 0.0
        self.qd = {}                              # joint 모드 목표 [q, dq]
        self.task = {}                            # task 모드 기준 (켤 때 손 위치·자세·관절)
        self.offset_from = np.zeros(3)
        self.offset_to = np.zeros(3)
        self.offset_t0 = -1e9
        self.bad_since = None
        side_name = {'l': 'left', 'r': 'right'}
        for s in a.arms:
            self.create_subscription(JointTrajectory, f'/leader/joint_trajectory_command_broadcaster_{side_name[s]}/joint_trajectory',
                                     lambda m, s=s: self.on_traj(s, m), 10)
        self.grip_pub = {s: self.create_publisher(JointTrajectory, f'/gripper_{s}_controller/joint_trajectory', 10) for s in a.arms}
        self.create_subscription(String, '/chambit/mode', lambda m: self.set_mode(m.data), 10)
        self.create_subscription(Vector3, '/chambit/offset', self.on_offset, 10)
        self.create_subscription(Vector3, '/chambit/stiffness', lambda m: self.set_K([m.x, m.y, m.z]), 10)
        self.create_subscription(Float64, '/chambit/box_mass', lambda m: self.set_box(m.data), 10)
        self.create_subscription(Bool, '/chambit/fric', lambda m: self.set_fric(m.data), 10)
        self.state_pub = self.create_publisher(String, '/chambit/arm_state', 10)
        self.log = open(a.log, 'w') if a.log else None
        if self.log:
            cols = ['t', 'mode'] + [f'{s}_{k}' for s in a.arms for k in
                                    ('px', 'py', 'pz', 'tx', 'ty', 'tz', 'ex', 'ey', 'ez')] + \
                   [f'{s}_tau{i}' for s in a.arms for i in range(1, 8)] + [f'{s}_q{i}' for s in a.arms for i in range(1, 8)]
            self.log.write(','.join(cols) + '\n')
        self.io.wait_ready()
        self.io.update_model()
        for s in a.arms:
            self.qd[s] = [self.io.q_arm(s), np.zeros(7)]          # 켤 때 자세 유지
        self.get_logger().info(f'시작: 모드 {self.mode}, 역할 {a.role} K {self.K.tolist()}, 관절 게인 ×{a.scale}, 마찰 보상 {self.fric_on}')
        self.create_timer(1.0 / a.rate, self.step)

    # ── 명령 받기 ──
    def on_traj(self, s, m):
        if not m.points:
            return
        pt = m.points[0]
        idx = {n: i for i, n in enumerate(m.joint_names)}
        if all(j in idx for j in P.JOINTS[s]):
            q = np.array([pt.positions[idx[j]] for j in P.JOINTS[s]])
            dq = np.array([pt.velocities[idx[j]] for j in P.JOINTS[s]]) if len(pt.velocities) == len(m.joint_names) else np.zeros(7)
            self.qd[s] = [q, dq]
        if P.GRIPPER[s] in idx:                                    # 그리퍼는 위치 모드 컨트롤러로 넘김
            g = JointTrajectory(joint_names=[P.GRIPPER[s]])
            g.points = [JointTrajectoryPoint(positions=[pt.positions[idx[P.GRIPPER[s]]]], time_from_start=pt.time_from_start)]
            self.grip_pub[s].publish(g)

    def set_mode(self, mode):
        if mode not in ('joint', 'task', 'gravity', 'hold'):
            self.get_logger().warn(f'모르는 모드 {mode}')
            return
        self.io.update_model()
        if mode in ('joint', 'hold'):
            for s in a.arms:
                self.qd[s] = [self.io.q_arm(s), np.zeros(7)]      # 지금 자세에서 시작 → 튀지 않음
            mode = 'joint'
        if mode == 'task':
            for s in a.arms:
                p, R = self.io.hand(s)
                self.task[s] = dict(p=p, R=R, q_nom=self.io.q_arm(s))
            self.offset_from = self.offset_to = np.zeros(3)
            self.offset_t0 = -1e9
        self.mode = mode
        self.bad_since = None
        self.get_logger().info(f'모드 → {mode}')

    def on_offset(self, m):
        now = time.time()
        self.offset_from = self.current_offset(now)[0]
        self.offset_to = np.array([m.x, m.y, m.z])
        self.offset_t0 = now
        self.get_logger().info(f'손 목표 이동 → offset {self.offset_to.round(3).tolist()} m ({a.move_time} s)')

    def current_offset(self, now):
        s, ds = quintic((now - self.offset_t0) / a.move_time)
        d = self.offset_to - self.offset_from
        return self.offset_from + s * d, ds / a.move_time * d      # 위치, 속도

    def set_K(self, K):
        self.K = np.array(K, float)
        self.get_logger().info(f'강성 → {self.K.tolist()} N/m')

    def set_box(self, m):
        self.box_mass = float(m)
        self.get_logger().info(f'박스 무게 보상 → {m} kg (손 하나 {m / 4:.2f} kg)')

    def set_fric(self, on):
        self.fric_on = bool(on)
        self.get_logger().info(f'마찰 보상 → {self.fric_on}')

    # ── 제어 한 주기 ──
    def step(self):
        io = self.io
        if not io.ready():
            return                                                  # 상태 끊김: 마지막 명령 유지 (컨트롤러가 유지함)
        io.update_model()
        now = time.time()
        row_p, row_tau, bad = [], [], False
        for s in a.arms:
            q, dq, g = io.q_arm(s), io.dq_arm(s), a.g_scale * io.gravity(s)
            p, R = io.hand(s)
            target, err = p, np.zeros(3)
            if self.mode == 'gravity':
                tau = g + io.friction(s, dq, self.fric_on)
            elif self.mode == 'joint':
                qd, dqd = self.qd[s]
                e = qd - q
                # 마찰 보상 속도: 목표가 움직이면 목표 속도, 멈춰 있으면 실제 속도 (시뮬 fric_src both와 같은 생각)
                v = np.where(np.abs(dqd) > P.FRIC_VEL_EPS, dqd, dq)
                tau = g + a.scale * (np.array(P.KP_JOINT) * e + np.array(P.KD_JOINT) * (dqd - dq)) + io.friction(s, v, self.fric_on)
                bad |= np.max(np.abs(e)) > 0.5
            else:                                                   # task
                J = io.jacobian(s)
                M = io.mass(s)
                Minv = np.linalg.inv(M)
                Lam = np.linalg.inv(J @ Minv @ J.T + 1e-6 * np.eye(6))   # 손끝 유효 질량 Λ (MR 11.4)
                off, voff = self.current_offset(now)
                tk = self.task[s]
                target = tk['p'] + off
                err = target - p
                e6 = np.concatenate([err, pin.log3(tk['R'] @ R.T)])     # 위치 오차, 자세 오차(회전 벡터)
                V = J @ dq
                Vd = np.concatenate([voff, np.zeros(3)])
                Kd6 = np.concatenate([self.K, P.K_ROT])
                D6 = 2 * P.ZETA * np.sqrt(np.clip(np.diag(Lam), 0, None) * Kd6)
                D6 = np.minimum(D6, np.diag(Lam) / (1.0 / a.rate))      # 100 Hz에서 감쇠가 너무 크면 발산 → 상한 Λ/T
                F = Kd6 * e6 + D6 * (Vd - V)                             # 손끝 스프링·댐퍼 (MR 11.64)
                tau_task = J.T @ F
                Jbar_T = Lam @ J @ Minv                                  # 영공간: 손을 안 움직이는 관절 방향만 (MR 11.66 다음)
                N = np.eye(7) - J.T @ Jbar_T
                tau_null = N @ (P.K_NULL * (tk['q_nom'] - q) - P.D_NULL * dq)
                tau_box = J[:3].T @ np.array([0.0, 0.0, self.box_mass / 4 * G])  # 손 하나가 박스 무게 1/4 받침
                dq_plan = np.linalg.pinv(J) @ Vd
                v = np.where(np.abs(dq_plan) > P.FRIC_VEL_EPS, dq_plan, dq)
                tau = tau_task + g + tau_null + tau_box + io.friction(s, v, self.fric_on)
                bad |= np.linalg.norm(err) > 0.15
            tau = io.send(s, tau)
            row_p += list(p) + list(target) + list(err)
            row_tau += list(tau)
        if bad:
            self.bad_since = self.bad_since or now
            if now - self.bad_since > 0.2:
                self.get_logger().error('오차가 너무 큼 → hold (지금 자세 유지)')
                self.set_mode('hold')
        else:
            self.bad_since = None
        if self.log:
            qs = [v for s in a.arms for v in io.q_arm(s)]
            self.log.write(','.join([f'{now:.3f}', self.mode] + [f'{v:.5f}' for v in row_p] + [f'{v:.3f}' for v in row_tau] +
                                    [f'{v:.4f}' for v in qs]) + '\n')
        if int(now * 2) != int((now - 1.0 / a.rate) * 2):          # 0.5 s마다 상태
            self.state_pub.publish(String(data=f'{self.mode} err_mm=' + ','.join(
                f'{np.linalg.norm(row_p[i * 9 + 6:i * 9 + 9]) * 1e3:.1f}' for i in range(len(a.arms)))))

    def shutdown(self):
        try:
            self.io.update_model()
            for s in a.arms:
                self.io.send(s, self.io.gravity(s))                  # 끝날 때 중력 토크만 남김
        finally:
            if self.log:
                self.log.close()


def main():
    rclpy.init()
    n = ArmNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.shutdown()
        n.get_logger().info('종료: 마지막 명령 = 중력 토크. 다음 동작 전에 팔을 받쳐 주세요')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
