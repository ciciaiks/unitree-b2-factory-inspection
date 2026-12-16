#!/usr/bin/env python3
"""同时记录足端世界坐标（x,y,z）与机身位姿，判断支撑期足端是否静止、方向是否正确。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

FEET = ['FL_foot', 'FR_foot']
data = {f: [] for f in FEET}
base = []


class T(Node):
    def __init__(self):
        super().__init__('foot_path')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.create_subscription(Odometry, '/odom', self.odom, 10)

    def odom(self, m):
        base.append((m.pose.pose.position.x, m.pose.pose.position.y))

    def sample(self):
        for f in FEET:
            try:
                tr = self.buf.lookup_transform('odom', f, rclpy.time.Time())
                p = tr.transform.translation
                data[f].append((p.x, p.y, p.z))
            except Exception:
                pass


rclpy.init()
n = T()
t0 = time.time()
while time.time() - t0 < 2.0:
    rclpy.spin_once(n, timeout_sec=0.05)
t0 = time.time()
while time.time() - t0 < 6.0:
    rclpy.spin_once(n, timeout_sec=0.02)
    n.sample()
    time.sleep(0.02)
rclpy.shutdown()

if base:
    print('base: x %.3f -> %.3f  (移动 %.3f m)' % (base[0][0], base[-1][0], base[-1][0] - base[0][0]))
for f in FEET:
    v = data[f]
    if not v:
        print(f, 'no data')
        continue
    xs = [p[0] for p in v]
    zs = [p[2] for p in v]
    print('%-8s x: %+.3f..%+.3f  抬腿 %.3f m' % (f, min(xs), max(xs), max(zs) - min(zs)))
