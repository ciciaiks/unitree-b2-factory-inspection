#!/usr/bin/env python3
"""B2 步态 v2：机身虚拟力 + 力分配 + 雅可比转置（VMC 思路，参考 unitree_guide）

和 v1（trot_ik，纯位置跟踪）的本质区别：
  v1：四条腿都只跟踪关节角，机身靠"位置误差"被动推动；
  v2：支撑腿**主动输出水平力**推动机身，摆动腿走轨迹；
      机身速度用 PD 闭环，力矩通过雅可比转置分配给关节。
      这就是宇树 junior_ctrl / MIT Cheetah 那套 VMC（virtual model control）的简化版。

结构：
  1. 机身级 PD：v_des（来自 /cmd_vel_safe）→ F_body = Kp_v·(v_des - v_meas)
  2. 力分配：每条支撑腿拿 F_body/4，再叠加偏航力矩的切向分量
  3. 雅可比转置：tau_i = J^T · [f_x, f_z]（矢状面两连杆）
  4. 摆动腿：关节 PD 跟踪抬腿轨迹
  5. 机身高度/姿态仍由 planar_stabilizer 保持

运行：
  ros2 run b2_gazebo trot_vmc.py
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
# 对角小跑：FL+RR / FR+RL
PHASE_OFFSET = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}
# 足端相对机身中心的水平位置（用于偏航力矩分配）
FOOT_XY = {
    'FL': (0.33, 0.19), 'FR': (0.33, -0.19),
    'RL': (-0.33, 0.19), 'RR': (-0.33, -0.19),
}

L = 0.35   # 大腿/小腿长度
HIP_H = 0.435   # 髋到足端的站姿垂直距离


def leg_ik(x, z):
    """足端 (x 前, z 下) → (q_thigh, q_calf)，站姿 origin 已烘入。"""
    reach = min(max(math.hypot(x, z), 0.12), 0.699)
    s = math.atan2(-x, -z)
    d = math.acos(max(-1.0, min(1.0, reach / (2.0 * L))))
    return (s + d) - 0.9, (s - d) + 0.9


def leg_jacobian(q_thigh, q_calf):
    """两连杆雅可比（把关节力矩映射到足端力：tau = J^T f）。"""
    a1 = 0.9 + q_thigh
    a2 = -0.9 + q_calf
    return [[-L * math.cos(a1), -L * math.cos(a2)],
            [L * math.sin(a1), L * math.sin(a2)]]


class TrotVMC(Node):
    def __init__(self):
        super().__init__('trot_vmc')

        self.declare_parameter('rate', 100.0)
        self.declare_parameter('freq', 1.6)
        self.declare_parameter('duty', 0.6)
        self.declare_parameter('step_lift', 0.06)
        self.declare_parameter('stand_z', -HIP_H)
        self.declare_parameter('kp_v', 220.0)      # 机身速度环增益 N/(m/s)
        self.declare_parameter('kp_w', 40.0)       # 偏航角速度环
        self.declare_parameter('max_body_force', 120.0)
        self.declare_parameter('kp_thigh', 120.0)
        self.declare_parameter('kp_calf', 120.0)
        self.declare_parameter('kp_hip', 40.0)
        self.declare_parameter('kd', 4.0)
        self.declare_parameter('max_torque', 80.0)
        self.declare_parameter('mode', 'continuous')   # step | continuous
        self.declare_parameter('step_cycles', 2.0)
        self.declare_parameter('cmd_topic', '/cmd_vel_safe')
        self.declare_parameter('cmd_timeout', 0.6)
        self.declare_parameter('direction', 1.0)

        g = self.get_parameter
        self.rate = float(g('rate').value)
        self.freq = float(g('freq').value)
        self.duty = float(g('duty').value)
        self.step_lift = float(g('step_lift').value)
        self.stand_z = float(g('stand_z').value)
        self.kp_v = float(g('kp_v').value)
        self.kp_w = float(g('kp_w').value)
        self.max_body_force = float(g('max_body_force').value)
        self.kp_thigh = float(g('kp_thigh').value)
        self.kp_calf = float(g('kp_calf').value)
        self.kp_hip = float(g('kp_hip').value)
        self.kd = float(g('kd').value)
        self.max_torque = float(g('max_torque').value)
        self.mode = str(g('mode').value).lower()
        self.step_cycles = float(g('step_cycles').value)
        self.cmd_timeout = float(g('cmd_timeout').value)
        self.direction = float(g('direction').value)

        self.phase = 0.0
        self.cycles_left = 0.0
        self.prev_active = False
        self.vx_cmd = 0.0
        self.vy_cmd = 0.0
        self.wz_cmd = 0.0
        self.last_cmd = None
        self.vx_meas = 0.0
        self.vy_meas = 0.0
        self.wz_meas = 0.0
        self.q = [0.0] * 12
        self.qd = [0.0] * 12
        self.have_js = False

        self.pub = self.create_publisher(
            Float64MultiArray, '/forward_effort_controller/commands', 10)
        self.create_subscription(Twist, str(g('cmd_topic').value),
                                 self._on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states',
                                 self._on_joint_state, 10)
        self.create_timer(1.0 / self.rate, self._tick)

        self.get_logger().info(
            'trot_vmc: %.0fHz freq=%.1f duty=%.2f kp_v=%.0f kp_w=%.0f'
            % (self.rate, self.freq, self.duty, self.kp_v, self.kp_w))

    # ---------- 回调 ----------
    def _on_cmd(self, msg):
        self.vx_cmd, self.vy_cmd, self.wz_cmd = (
            msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def _on_odom(self, msg):
        tw = msg.twist.twist
        self.vx_meas, self.vy_meas = tw.linear.x, tw.linear.y
        self.wz_meas = tw.angular.z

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

        # ---- 机身级 PD：期望水平力 + 偏航力矩 ----
        fx = 0.0
        fy = 0.0
        tz = 0.0
        if moving:
            fx = self.kp_v * (vx - self.vx_meas)
            fy = self.kp_v * (vy - self.vy_meas)
            tz = self.kp_w * (wz - self.wz_meas)
            n = math.hypot(fx, fy)
            if n > self.max_body_force:
                fx *= self.max_body_force / n
                fy *= self.max_body_force / n

        # ---- 每条腿：支撑腿出力，摆动腿走轨迹 ----
        tau = Float64MultiArray()
        tau.data = [0.0] * 12
        for leg in LEGS:
            ph = (self.phase + PHASE_OFFSET[leg]) % 1.0
            stance = moving and ph < self.duty
            b = BASE[leg]

            if stance:
                # 力分配：平均分 + 偏航切向分量
                rx, ry = FOOT_XY[leg]
                fxi = fx / 4.0 + tz * (-ry) / 0.4
                fyi = fy / 4.0 + tz * (rx) / 0.4
                # 矢状面只用 x 分量；y 方向靠髋关节（这里简化为 0）
                q1 = self.q[b + 1]
                q2 = self.q[b + 2]
                j = leg_jacobian(q1, q2)
                # tau = J^T f，取 (fx, 0)
                tx = j[0][0] * fxi + j[1][0] * 0.0
                tc = j[0][1] * fxi + j[1][1] * 0.0

                # 叠加关节 PD 保持姿态（防止腿被压塌）
                tx += self.kp_thigh * (0.0 - self.q[b + 1]) - self.kd * self.qd[b + 1]
                tc += self.kp_calf * (0.0 - self.q[b + 2]) - self.kd * self.qd[b + 2]

                tau.data[b + 0] = 0.0
                tau.data[b + 1] = max(-self.max_torque, min(self.max_torque, tx))
                tau.data[b + 2] = max(-self.max_torque, min(self.max_torque, tc))
            else:
                # 摆动相：抬腿前摆（关节 PD 跟踪 IK 解）
                if not moving:
                    fx_t, fz_t = 0.0, self.stand_z
                else:
                    s = (ph - self.duty) / (1.0 - self.duty)
                    fx_t = -0.06 + 0.12 * s
                    fz_t = self.stand_z + self.step_lift * math.sin(math.pi * s)
                q1d, q2d = leg_ik(fx_t, fz_t)
                t1 = (self.kp_thigh * (q1d - self.q[b + 1])
                      - self.kd * self.qd[b + 1])
                t2 = (self.kp_calf * (q2d - self.q[b + 2])
                      - self.kd * self.qd[b + 2])
                tau.data[b + 0] = 0.0
                tau.data[b + 1] = max(-self.max_torque, min(self.max_torque, t1))
                tau.data[b + 2] = max(-self.max_torque, min(self.max_torque, t2))

        if not self.have_js:
            tau.data = [0.0] * 12
        self.pub.publish(tau)


def main(args=None):
    rclpy.init(args=args)
    node = TrotVMC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
