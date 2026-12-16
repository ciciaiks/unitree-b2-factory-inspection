#!/usr/bin/env python3
"""打印 (机身x, 足端x, 足端z) 序列，直观看支撑/摆动是否合理。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

rows = []


class S(Node):
    def __init__(self):
        super().__init__('seq')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.bx = None
        self.create_subscription(Odometry, '/odom', self.o, 10)

    def o(self, m):
        self.bx = m.pose.pose.position.x


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
t0 = time.time()
last = 0
while time.time() - t0 < 5.0:
    rclpy.spin_once(n, timeout_sec=0.01)
    try:
        tr = n.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        t = time.time() - t0
        if t - last > 0.1:
            last = t
            rows.append((t, n.bx, tr.transform.translation.x, tr.transform.translation.z))
    except Exception:
        pass
    time.sleep(0.01)
rclpy.shutdown()

print('%6s %8s %8s %8s %10s' % ('t', 'body_x', 'foot_x', 'foot_z', 'rel(f-b)'))
for t, b, fx, fz in rows:
    print('%6.2f %8.3f %8.3f %8.3f %10.3f' % (t, b, fx, fz, fx - b))
