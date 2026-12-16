#!/usr/bin/env python3
"""采样一条腿的足端世界 x，看支撑期是否不动、摆动期是否前跳（判断方向与滑步）。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros

xs = []


class T(Node):
    def __init__(self):
        super().__init__('one_foot')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)

    def sample(self):
        try:
            tr = self.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
            xs.append((tr.transform.translation.x, tr.transform.translation.z))
        except Exception:
            pass


rclpy.init()
n = T()
t0 = time.time()
while time.time() - t0 < 2:
    rclpy.spin_once(n, timeout_sec=0.05)
t0 = time.time()
while time.time() - t0 < 4.0:
    rclpy.spin_once(n, timeout_sec=0.01)
    n.sample()
    time.sleep(0.02)
rclpy.shutdown()

print('samples', len(xs))
step = max(1, len(xs) // 40)
for i in range(0, len(xs), step):
    x, z = xs[i]
    print('x=%+.3f z=%+.3f %s' % (x, z, '*' if z > 0.06 else ''))
