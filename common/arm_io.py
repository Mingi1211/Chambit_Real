"""실물 팔 공통 — 관절 상태 받기, URDF로 중력·자코비안 계산, 토크를 모터 명령으로 보내기. 김민기 (12/17)

전류 모드 bringup(bringup/make_current_bringup.py)에서만 씀. 로봇 컨테이너 안에서 실행.
  받는 것: /joint_states (팔·리프트·머리 관절 위치·속도), /robot_description (URDF)
  보내는 것: /arm_{r,l}_effort_controller/commands (관절 7개 effort 명령 = 원하는 토크 / C)
계산 (Pinocchio, MR 식):
  g(q)  중력 토크            MR 8.1 (동역학 방정식의 g)
  J(q)  손끝 자코비안 6×7     MR 5.1 (base_link 축 기준: 앞 3줄 = 선속도, 뒤 3줄 = 각속도)
  M(q)  관절 질량 행렬        MR 8.1
"""
import time

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

import robot_params as P


class ArmIO:
    def __init__(self, node, arms=('r', 'l')):
        self.node, self.arms = node, list(arms)
        self.pos, self.vel, self.eff, self.t_state = {}, {}, {}, 0.0
        self.model = None
        node.create_subscription(JointState, '/joint_states', self._on_js, 50)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, '/robot_description', self._on_urdf, qos)
        self.pub = {s: node.create_publisher(Float64MultiArray, f'/arm_{s}_effort_controller/commands', 10) for s in self.arms}

    # ── 받기 ──
    def _on_js(self, m):
        vel = m.velocity if len(m.velocity) == len(m.name) else [0.0] * len(m.name)
        eff = m.effort if len(m.effort) == len(m.name) else [float('nan')] * len(m.name)
        for n, p, v, e in zip(m.name, m.position, vel, eff):
            self.pos[n], self.vel[n], self.eff[n] = p, v, e
        self.t_state = time.time()

    def _on_urdf(self, m):
        if self.model is None:
            self.model = pin.buildModelFromXML(m.data)
            self.data = self.model.createData()
            self.fid = {s: self.model.getFrameId(P.EE_FRAME[s]) for s in self.arms}
            # 팔 관절 7개가 Pinocchio 속도 벡터(v)에서 몇 번째인지
            self.vi = {s: [self.model.joints[self.model.getJointId(j)].idx_v for j in P.JOINTS[s]] for s in self.arms}
            self.lo = {s: [self.model.lowerPositionLimit[self.model.joints[self.model.getJointId(j)].idx_q] for j in P.JOINTS[s]] for s in self.arms}
            self.hi = {s: [self.model.upperPositionLimit[self.model.joints[self.model.getJointId(j)].idx_q] for j in P.JOINTS[s]] for s in self.arms}
            self.node.get_logger().info(f'URDF 읽음: 관절 {self.model.njoints - 1}개')

    def ready(self):
        return self.model is not None and all(j in self.pos for s in self.arms for j in P.JOINTS[s]) \
            and time.time() - self.t_state < 0.1

    def wait_ready(self, timeout=10.0):
        t = time.time() + timeout
        while time.time() < t and not self.ready():
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if not self.ready():
            raise RuntimeError('관절 상태/URDF가 안 들어옴 — bringup 확인')

    def q_arm(self, s):
        return np.array([self.pos[j] for j in P.JOINTS[s]])

    def dq_arm(self, s):
        return np.array([self.vel[j] for j in P.JOINTS[s]])

    def tau_meas(self, s):
        """모터가 보고하는 실제 토크 추정 [N·m] = /joint_states effort(공칭 환산 Present Current) × C"""
        return np.array([self.eff.get(j, float('nan')) for j in P.JOINTS[s]]) * np.array(P.C[s])

    # ── 계산 ──
    def update_model(self):
        """지금 관절 상태로 Pinocchio 계산 (리프트·머리 포함 전체 q, 상태에 없는 관절은 0)"""
        m = self.model
        q = pin.neutral(m)
        for jid in range(1, m.njoints):
            name, jt = m.names[jid], m.joints[jid]
            if name not in self.pos:
                continue
            if jt.nq == 1:
                q[jt.idx_q] = self.pos[name]
            elif jt.nq == 2:                                    # 무한 회전 관절(바퀴): cos, sin
                q[jt.idx_q], q[jt.idx_q + 1] = np.cos(self.pos[name]), np.sin(self.pos[name])
        self.q_full = q
        pin.computeJointJacobians(m, self.data, q)
        pin.updateFramePlacements(m, self.data)
        self.g_full = pin.computeGeneralizedGravity(m, self.data, q)
        self.M_full = pin.crba(m, self.data, q)

    def gravity(self, s):
        return self.g_full[self.vi[s]]

    def hand(self, s):
        """손끝 위치 p (base_link 기준... 정확히는 URDF 루트 기준), 자세 R"""
        o = self.data.oMf[self.fid[s]]
        return o.translation.copy(), o.rotation.copy()

    def jacobian(self, s):
        return pin.getFrameJacobian(self.model, self.data, self.fid[s], pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self.vi[s]]

    def mass(self, s):
        return self.M_full[np.ix_(self.vi[s], self.vi[s])]

    # ── 마찰 (MR 그림 8.13(c)) ──
    @staticmethod
    def friction(s, v, on=True):
        if not on:
            return np.zeros(7)
        v = np.asarray(v)
        sgn = np.where(np.abs(v) > P.FRIC_VEL_EPS, np.sign(v), 0.0)
        return np.array(P.FRIC_C[s]) * sgn + np.array(P.FRIC_V[s]) * v

    # ── 보내기 ──
    def send(self, s, tau, tau_max=None):
        """원하는 관절 토크 τ [N·m] → 최대값으로 자르고 → effort 명령 = τ / C
        tau_max: 관절별 상한을 바꿀 때만 (정지 마찰 측정에서 재는 관절만 키움)"""
        lim = np.array(P.TAU_MAX if tau_max is None else tau_max, float)
        tau = np.clip(np.asarray(tau, float), -lim, lim)
        cmd = tau / np.array(P.C[s])
        self.pub[s].publish(Float64MultiArray(data=[float(c) for c in cmd]))
        return tau

    def near_limit(self, s):
        q = self.q_arm(s)
        return [i + 1 for i in range(7) if min(q[i] - self.lo[s][i], self.hi[s][i] - q[i]) < P.LIMIT_MARGIN]
