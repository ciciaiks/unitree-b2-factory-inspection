#!/usr/bin/env python3
"""标定：给 FL 两个已知 IK 解，测实际足端 x，看几何增益是否 1:1。"""
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import tf2_ros

L = 0.35


def ik(x, z):
    reach = math.hypot(x, z)
    reach = min(max(reach, 0.12), 2.0 * L - 0.002)
    s = math.atan2(-x, -z)
    d = math.acos(max(-1, min(1, reach / (2.0 * L))))
    return s + d, s - d


class Cal(Node):
    def __init__(self):
        super().__init__('cal')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Float64MultiArray,
                                         '/forward_position_controller/commands', 10)

    def set_leg(self, x, z):
        q1, q2 = ik(x, z)
        vals = [0.0] * 12
        vals[1], vals[2] = q1, q2          # FL
        vals[4], vals[5] = q1, q2          # FR
        vals[7], vals[8] = q1, q2          # RL
        vals[10], vals[11] = q1, q2        # RR
        msg = Float64MultiArray()
        msg.data = vals
        for _ in range(5):
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)

    def foot(self):
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.02)
        tr = self.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        return tr.transform.translation.x, tr.transform.translation.z


rclpy.init()
n = Cal()
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)

for x in (0.10, 0.0, -0.10):
    n.set_leg(x, -0.50)
    time.sleep(0.6)
    fx, fz = n.foot()
    print('指令 fx=%+.2f -> 实际足端 x=%+.3f (相对髋需减 0.3285)' % (x, fx))
rclpy.shutdown()
