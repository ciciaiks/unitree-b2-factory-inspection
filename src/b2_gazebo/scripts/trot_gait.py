#!/usr/bin/env python3
"""B2 步态发生器（视觉步态 / 物理步态共用）

关键：步态由 **速度指令** 驱动，不是由里程计驱动。
  - 视觉步态（walk 模型）：planar_move 消费 /cmd_vel_safe 让机身前移，
    本节点让腿跟着摆；
  - 物理步态（physical 模型）：没有 planar_move，机身前移**只能**靠腿蹬地，
    所以本节点必须读 /cmd_vel_safe 决定"迈不迈、迈多快、朝哪个方向迈"。

话题：
  订阅 /cmd_vel_safe（保险杠处理后的指令）
  发布 /forward_position_controller/commands（12 个关节角，顺序同 ros2_control_walk.yaml）

参数：
  stand_thigh / stand_calf : 站立角。walk 模型用 0.9 / -1.8；
                             physical 模型把站姿烘进了关节 origin，用 0.0 / 0.0
  amplitude                : 大腿摆幅（rad）
  min_freq / max_freq      : 步频范围（Hz）
  v_max                    : 达到最高步频对应的速度（m/s）
  direction                : +1 / -1，走反了就把这个反过来
  cmd_timeout              : 多久没收到指令就站立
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

PHASE = {'FL': 0.0, 'RR': 0.0, 'FR': math.pi, 'RL': math.pi}
BASE = {'FL': 0, 'FR': 3, 'RL': 6, 'RR': 9}


class TrotGait(Node):
    def __init__(self):
        super().__init__('trot_gait')

        self.declare_parameter('rate', 100.0)
        self.declare_parameter('amplitude', 0.14)
        self.declare_parameter('stand_thigh', 0.9)
        self.declare_parameter('stand_calf', -1.8)
        self.declare_parameter('min_freq', 1.0)
        self.declare_parameter('max_freq', 1.8)
        self.declare_parameter('v_max', 0.25)
        self.declare_parameter('stop_speed', 0.02)
        self.declare_parameter('turn_gain', 0.3)
        self.declare_parameter('direction', 1.0)
        self.declare_parameter('cmd_topic', '/cmd_vel_safe')
        self.declare_parameter('cmd_timeout', 0.6)
        self.declare_parameter('max_actual_speed', 0.30)
        # mode=step   ：按一下只走 fixed 步（默认，"点动"）
        # mode=continuous：按住持续走
        self.declare_parameter('mode', 'step')
        self.declare_parameter('step_cycles', 1.0)   # 一次按键走几个步态周期
        # control_mode=position：直接发目标角度（视觉步态）
        # control_mode=effort  ：发力矩 tau=Kp*(q_des-q)-Kd*qd（物理步态）
        self.declare_parameter('control_mode', 'position')
        self.declare_parameter('out_topic',
                               '/forward_position_controller/commands')
        self.declare_parameter('kp_thigh', 60.0)
        self.declare_parameter('kp_calf', 60.0)
        self.declare_parameter('kp_hip', 40.0)
        self.declare_parameter('kd', 3.0)
        self.declare_parameter('max_torque', 40.0)

        self.rate = float(self.get_parameter('rate').value)
        self.amp = float(self.get_parameter('amplitude').value)
        self.stand_thigh = float(self.get_parameter('stand_thigh').value)
        self.stand_calf = float(self.get_parameter('stand_calf').value)
        self.min_freq = float(self.get_parameter('min_freq').value)
        self.max_freq = float(self.get_parameter('max_freq').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.stop_speed = float(self.get_parameter('stop_speed').value)
        self.turn_gain = float(self.get_parameter('turn_gain').value)
        self.direction = float(self.get_parameter('direction').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.max_actual_speed = float(
            self.get_parameter('max_actual_speed').value)
        self.mode = str(self.get_parameter('mode').value).lower()
        self.step_cycles = float(self.get_parameter('step_cycles').value)
        self.control_mode = str(self.get_parameter('control_mode').value).lower()
        self.out_topic = str(self.get_parameter('out_topic').value)
        self.kp_thigh = float(self.get_parameter('kp_thigh').value)
        self.kp_calf = float(self.get_parameter('kp_calf').value)
        self.kp_hip = float(self.get_parameter('kp_hip').value)
        self.kd = float(self.get_parameter('kd').value)
        self.max_torque = float(self.get_parameter('max_torque').value)

        self.phase = 0.0
        self.amp_now = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd = None
        self.actual_speed = 0.0
        self.actual_wz = 0.0
        self.cycles_left = 0.0     # step 模式下剩余步态周期
        self.prev_cmd_active = False
        self.q = [0.0] * 12        # 当前关节角（来自 /joint_states）
        self.qd = [0.0] * 12       # 当前关节角速度
        self.have_js = False

        self.pub = self.create_publisher(
            Float64MultiArray, self.out_topic, 10)
        self.create_subscription(
            Twist, str(self.get_parameter('cmd_topic').value), self._on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states',
                                 self._on_joint_state, 10)
        self.create_timer(1.0 / self.rate, self._tick)

        self.get_logger().info(
            'trot_gait: rate=%.0fHz amp=%.2f freq=%.1f~%.1f stand=(%.2f,%.2f) dir=%.0f'
            % (self.rate, self.amp, self.min_freq, self.max_freq,
               self.stand_thigh, self.stand_calf, self.direction))

    def _on_cmd(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        self.last_cmd = self.get_clock().now()

    def _on_odom(self, msg):
        tw = msg.twist.twist
        self.actual_speed = math.hypot(tw.linear.x, tw.linear.y)
        self.actual_wz = tw.angular.z

    def _on_joint_state(self, msg):
        """按 JOINT_ORDER 缓存关节角/角速度，供力矩 PD 使用。"""
        for i, name in enumerate(JOINT_ORDER):
            if name in msg.name:
                k = msg.name.index(name)
                if k < len(msg.position):
                    self.q[i] = msg.position[k]
                if k < len(msg.velocity):
                    self.qd[i] = msg.velocity[k]
        self.have_js = True

    def _tick(self):
        stale = True
        if self.last_cmd is not None:
            dt = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
            stale = dt > self.cmd_timeout

        speed = 0.0 if stale else math.hypot(self.vx, self.vy)
        turn = 0.0 if stale else abs(self.wz)
        activity = speed + self.turn_gain * turn
        cmd_active = activity > self.stop_speed

        # ---- "点动"：只在指令的上升沿触发一次步态 ----
        # 按一下键 → 指令从 0 跳到非 0 → 触发 step_cycles 个完整周期；
        # 周期走完自动停在相位 0（腿回到站姿），必须松手再按才会再走一步。
        if cmd_active and not self.prev_cmd_active:
            self.cycles_left = self.step_cycles
            self.get_logger().info('触发一步（%.1f 个周期）' % self.step_cycles,
                                   throttle_duration_sec=0.5)
        self.prev_cmd_active = cmd_active

        if self.mode == 'step':
            stepping = self.cycles_left > 0.0
        else:
            stepping = cmd_active

        ratio = min(1.0, activity / max(self.v_max, 1e-3))
        freq = self.min_freq + (self.max_freq - self.min_freq) * ratio

        # ---- 速度调节器：实际速度远超指令就收腿当刹车 ----
        over = 0.0
        if stepping and self.actual_speed > self.max_actual_speed:
            over = self.actual_speed / max(self.max_actual_speed, 1e-3)
        if stepping and self.actual_speed > max(0.06, speed * 1.3):
            stepping = False

        target_amp = self.amp if stepping else 0.0
        self.amp_now += (target_amp - self.amp_now) * 0.04

        if stepping:
            dphase = 2.0 * math.pi * freq / self.rate
            if over > 1.0:
                dphase /= over            # 超速时降步频
            self.phase += dphase
            if self.phase >= 2.0 * math.pi:
                self.phase -= 2.0 * math.pi
                if self.mode == 'step':
                    self.cycles_left -= 1.0
                    if self.cycles_left <= 0.0:
                        self.phase = 0.0      # 走完整周期，停在站姿相位

        # 前进/后退方向：vx<0 时相位反过来，腿往反方向扫
        sgn = self.direction
        if not stale and self.vx < 0.0:
            sgn = -sgn

        cmd = Float64MultiArray()
        cmd.data = [0.0] * 12
        for leg, offset in PHASE.items():
            s = math.sin(self.phase + offset) * self.amp_now * sgn
            base = BASE[leg]
            cmd.data[base + 0] = 0.0
            cmd.data[base + 1] = self.stand_thigh + s
            cmd.data[base + 2] = self.stand_calf - 2.0 * s

        if self.control_mode == 'effort':
            # 力矩 PD：tau = Kp*(q_des - q) - Kd*qd，限幅后发出去
            tau = Float64MultiArray()
            tau.data = []
            for i, name in enumerate(JOINT_ORDER):
                if not self.have_js:
                    tau.data.append(0.0)
                    continue
                if name.endswith('_hip_joint'):
                    kp = self.kp_hip
                elif 'thigh' in name:
                    kp = self.kp_thigh
                else:
                    kp = self.kp_calf
                t = kp * (cmd.data[i] - self.q[i]) - self.kd * self.qd[i]
                tau.data.append(
                    max(-self.max_torque, min(self.max_torque, t)))
            self.pub.publish(tau)
        else:
            self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TrotGait()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
