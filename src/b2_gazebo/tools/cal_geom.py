#!/usr/bin/env python3
"""标定真实腿部几何：给定关节角，测量实际足端在髋系下的位置，反推有效腿长。"""
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import tf2_ros

tests = [0.55, 0.70, 0.85, 1.00, 1.15]


class Cal(Node):
    def __init__(self):
        super().__init__('cal')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Float64MultiArray,
                                         '/forward_position_controller/commands', 10)

    def send(self, vals):
        msg = Float64MultiArray()
        msg.data = vals
        t0 = time.time()
        while time.time() - t0 < 0.8:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)

    def foot_rel(self):
        for _ in range(6):
            rclpy.spin_once(self, timeout_sec=0.02)
        fb = self.buf.lookup_transform('odom', 'base_link', rclpy.time.Time())
        ff = self.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        bx, bz = fb.transform.translation.x, fb.transform.translation.z
        fx, fz = ff.transform.translation.x, ff.transform.translation.z
        return fx - bx, fz - bz


rclpy.init()
n = Cal()
t0 = time.time()
while time.time() - t0 < 2.0:
    rclpy.spin_once(n, timeout_sec=0.05)

print('q_thigh  q_calf   foot_x(rel base)  foot_z(rel base)   reach   有效L')
for q in tests:
    vals = [0.0, 0.9, -0.9] * 4          # 全部腿先站姿
    vals[1], vals[2] = q, -q             # FL 单独换
    n.send(vals)
    x, z = n.foot_rel()
    reach = math.hypot(x - 0.3285, z + 0.13)   # 减髋偏移
    L_eff = reach / (2.0 * math.cos(q))
    print('  %5.2f   %5.2f    %+10.4f      %+10.4f    %.4f    %.4f'
          % (q, -q, x, z, reach, L_eff))
rclpy.shutdown()
