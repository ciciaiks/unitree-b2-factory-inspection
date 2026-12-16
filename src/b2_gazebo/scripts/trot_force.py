#!/usr/bin/env python3
"""B2 步态 v3：笛卡尔力控（VMC + 竖直支撑力），对标 unitree_guide 的 junior_ctrl

v1/v2 失败的根本原因：只做了"关节 PD"或"只有水平力的 J^T f"，
腿没有真正承担体重，机身靠刚度硬撑 → 一调增益就振荡。

v3 的结构（和 junior_ctrl 一致）：
  1. 足端状态：由关节角/角速度经正运动学与雅可比换算（位置、速度）
  2. 支撑腿：足端力 f = [f_x, f_z]
       f_z = (m·g)/4 + kp_z·(h_des − h) − kd_z·v_z      ← 竖直支撑（关键）
       f_x = 机身速度环输出/4 + 偏航切向分量
     关节力矩 tau = Jᵀ·f
  3. 摆动腿：笛卡尔 PD 跟踪足端轨迹
       f = kp_c·(p_des − p) − kd_c·v
       tau = Jᵀ·f
  4. 控制频率 200 Hz（接近真机的低频档），物理步长 2 ms

机身姿态（roll/pitch）不需要这层管——planar_stabilizer 用角速度 PD 保持。
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINT_ORDER = [
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
]
LEGS = ['FL', 'FR', 'RL', 'RR']
BASE = {'FL': 0, 'FR': 3, 'RL': 6, 'RR': 9}
PHASE_OFFSET = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}
FOOT_XY = {
    'FL': (0.33, 0.19), 'FR': (0.33, -0.19),
    'RL': (-0.33, 0.19), 'RR': (-0.33, -0.19),
}

L = 0.35           # 大腿/小腿长度
HIP_Z = 0.435      # 站姿髋到足端垂直距离


def leg_fk(q1, q2):
    a1 = 0.9 + q1
    a2 = -0.9 + q2
    return (-L * (math.sin(a1) + math.sin(a2)),
            -L * (math.cos(a1) + math.cos(a2)))


def leg_jac(q1, q2):
    a1 = 0.9 + q1
    a2 = -0.9 + q2
    return [[-L * math.cos(a1), -L * math.cos(a2)],
            [L * math.sin(a1), L * math.sin(a2)]]


def leg_ik(x, z):
    reach = min(max(math.hypot(x, z), 0.12), 0.699)
    s = math.atan2(-x, -z)
    d = math.acos(max(-1.0, min(1.0, reach / (2.0 * L))))
    return (s + d) - 0.9, (s - d) + 0.9


class TrotForce(Node):
    def __init__(self):
        super().__init__('trot_force')

        g = self.declare_parameter
        g('rate', 200.0)
        g('freq', 1.4)
        g('duty', 0.6)
        g('step_lift', 0.07)
        g('max_step', 0.16)
        g('stand_z', -HIP_Z)
        g('body_mass', 60.0)        # kg，含腿
        g('body_height', 0.52)      # 期望机身高度
        g('kp_z', 1800.0)           # 高度刚度 N/m
        g('kd_z', 60.0)
        g('kp_v', 260.0)            # 速度环 N/(m/s)
        g('kp_w', 45.0)             # 偏航环
        g('kp_cart', 700.0)         # 摆动腿笛卡尔刚度 N/m
        g('kd_cart', 25.0)
        g('max_foot_force', 260.0)
        g('max_torque', 110.0)
        g('mode', 'continuous')
        g('step_cycles', 2.0)
        g('cmd_topic', '/cmd_vel_safe')
        g('cmd_timeout', 0.6)
        g('direction', 1.0)
        g('force_sign', 1.0)        # 推不动就改成 -1

        p = self.get_parameter
        self.rate = float(p('rate').value)
        self.freq = float(p('freq').value)
        self.duty = float(p('duty').value)
        self.step_lift = float(p('step_lift').value)
        self.max_step = float(p('max_step').value)
        self.stand_z = float(p('stand_z').value)
        self.mass = float(p('body_mass').value)
        self.body_height = float(p('body_height').value)
        self.kp_z = float(p('kp_z').value)
        self.kd_z = float(p('kd_z').value)
        self.kp_v = float(p('kp_v').value)
        self.kp_w = float(p('kp_w').value)
        self.kp_cart = float(p('kp_cart').value)
        self.kd_cart = float(p('kd_cart').value)
        self.max_foot_force = float(p('max_foot_force').value)
        self.max_torque = float(p('max_torque').value)
        self.mode = str(p('mode').value).lower()
        self.step_cycles = float(p('step_cycles').value)
        self.cmd_timeout = float(p('cmd_timeout').value)
        self.direction = float(p('direction').value)
        self.force_sign = float(p('force_sign').value)

        self.phase = 0.0
        self.cycles_left = 0.0
        self.prev_active = False
        self.vx_cmd = self.vy_cmd = self.wz_cmd = 0.0
        self.last_cmd = None
        self.vx_meas = self.vy_meas = self.wz_meas = 0.0
        self.body_z = HIP_Z
        self.vz_meas = 0.0
        self.q = [0.0] * 12
        self.qd = [0.0] * 12
        self.have_js = False

        self.pub = self.create_publisher(
            Float64MultiArray, '/forward_effort_controller/commands', 10)
        self.create_subscription(Twist, str(p('cmd_topic').value),
                                 self._on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states',
                                 self._on_joint_state, 10)
        self.create_timer(1.0 / self.rate, self._tick)

        self.get_logger().info(
            'trot_force: %.0fHz freq=%.1f mass=%.0fkg kp_z=%.0f kp_cart=%.0f'
            % (self.rate, self.freq, self.mass, self.kp_z, self.kp_cart))

    # ---------- 回调 ----------
    def _on_cmd(self, msg):
        self.vx_cmd, self.vy_cmd, self.wz_cmd = (
            msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def _on_odom(self, msg):
        tw = msg.twist.twist
        self.vx_meas, self.vy_meas = tw.linear.x, tw.linear.y
        self.wz_meas = tw.angular.z
        self.body_z = msg.pose.pose.position.z
        self.vz_meas = tw.linear.z

    def _on_joint_state(self, msg):
        for i, name in enumerate(JOINT_ORDER):
            if name in msg.name:
                k = msg.name.index(name)
                if k < len(msg.position):
                    self.q[i] = msg.position[k]
                if k < len(msg.velocity):
                    self.qd[i] = msg.velocity[k]
        self.have_js = True

    # ---------- 主循环 ----------
    def _tick(self):
        stale = True
        if self.last_cmd is not None:
            dt = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
            stale = dt > self.cmd_timeout

        vx = 0.0 if stale else self.vx_cmd * self.direction
        vy = 0.0 if stale else self.vy_cmd
        wz = 0.0 if stale else self.wz_cmd

        active = abs(vx) + abs(vy) + abs(wz) > 0.02
        if active and not self.prev_active:
            self.cycles_left = self.step_cycles
        self.prev_active = active
        moving = (self.cycles_left > 0.0) if self.mode == 'step' else active

        if moving:
            self.phase += self.freq / self.rate
            if self.phase >= 1.0:
                self.phase -= 1.0
                if self.mode == 'step':
                    self.cycles_left -= 1.0
                    if self.cycles_left <= 0.0:
                        self.phase = 0.0

        # 机身级：竖直支撑（重力 + 高度 PD）+ 速度环 + 偏航
        fz_total = (self.mass * 9.81
                    + self.kp_z * (self.body_height - self.body_z)
                    - self.kd_z * self.vz_meas)
        fz_each = fz_total / 4.0
        fx_body = 0.0
        fy_body = 0.0
        tz = 0.0
        if moving:
            fx_body = self.kp_v * (vx - self.vx_meas)
            fy_body = self.kp_v * (vy - self.vy_meas)
            tz = self.kp_w * (wz - self.wz_meas)

        t_stance = self.duty / self.freq
        step_len = max(-self.max_step, min(self.max_step, vx * t_stance)) * self.direction

        tau = Float64MultiArray()
        tau.data = [0.0] * 12

        for leg in LEGS:
            b = BASE[leg]
            q1, q2 = self.q[b + 1], self.q[b + 2]
            qd1, qd2 = self.qd[b + 1], self.qd[b + 2]
            px, pz = leg_fk(q1, q2)
            j = leg_jac(q1, q2)
            vx_f = j[0][0] * qd1 + j[0][1] * qd2
            vz_f = j[1][0] * qd1 + j[1][1] * qd2

            ph = (self.phase + PHASE_OFFSET[leg]) % 1.0
            stance = moving and ph < self.duty

            if stance or not moving:
                rx, ry = FOOT_XY[leg]
                fxi = fx_body / 4.0 + tz * (-ry) / 0.4
                fzi = fz_each
                fx = self.force_sign * fxi
                fz = self.force_sign * fzi
            else:
                s = (ph - self.duty) / (1.0 - self.duty)
                xd = -step_len * 0.5 + step_len * s
                zd = self.stand_z + self.step_lift * math.sin(math.pi * s)
                fx = self.kp_cart * (xd - px) - self.kd_cart * vx_f
                fz = self.kp_cart * (zd - pz) - self.kd_cart * vz_f

            n = math.hypot(fx, fz)
            if n > self.max_foot_force:
                fx *= self.max_foot_force / n
                fz *= self.max_foot_force / n

            # tau = J^T f
            t1 = j[0][0] * fx + j[1][0] * fz
            t2 = j[0][1] * fx + j[1][1] * fz

            tau.data[b + 0] = 0.0
            tau.data[b + 1] = max(-self.max_torque, min(self.max_torque, t1))
            tau.data[b + 2] = max(-self.max_torque, min(self.max_torque, t2))

        if not self.have_js:
            tau.data = [0.0] * 12
        self.pub.publish(tau)


def main(args=None):
    rclpy.init(args=args)
    node = TrotForce()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
