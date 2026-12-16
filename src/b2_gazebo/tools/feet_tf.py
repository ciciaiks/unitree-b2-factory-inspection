#!/usr/bin/env python3
"""用 TF 记录四个足端在 odom 系下的高度，判断是否真的触地/抬腿。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros

FEET = ['FL_foot', 'FR_foot', 'RL_foot', 'RR_foot']


class T(Node):
    def __init__(self):
        super().__init__('foot_tf')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.data = {f: [] for f in FEET}

    def sample(self):
        for f in FEET:
            try:
                tr = self.buf.lookup_transform('odom', f, rclpy.time.Time())
                self.data[f].append(tr.transform.translation.z)
            except Exception:
                pass


rclpy.init()
n = T()
# 等 TF 就绪
t0 = time.time()
while time.time() - t0 < 2.0:
    rclpy.spin_once(n, timeout_sec=0.05)

print('t=0..3s 记录足端高度：')
t0 = time.time()
while time.time() - t0 < 4.0:
    rclpy.spin_once(n, timeout_sec=0.02)
    n.sample()
    time.sleep(0.02)

for f in FEET:
    v = n.data[f]
    if v:
        print('%-8s n=%3d  min=%.3f  max=%.3f  amp=%.3f' % (f, len(v), min(v), max(v), max(v) - min(v)))
    else:
        print(f, 'no data')
rclpy.shutdown()
