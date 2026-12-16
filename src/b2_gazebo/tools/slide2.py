#!/usr/bin/env python3
"""用仿真时间测量：起步后 1.2 s 内，支撑脚在世界系是否静止。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

rows = []


class S(Node):
    def __init__(self):
        super().__init__('slide2')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.bx = None
        self.t = None
        self.create_subscription(Odometry, '/odom', self.o, 10)

    def o(self, m):
        self.bx = m.pose.pose.position.x
        self.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
while n.t is None:
    rclpy.spin_once(n, timeout_sec=0.05)
ts = n.t
while True:
    rclpy.spin_once(n, timeout_sec=0.01)
    if n.t is None:
        continue
    try:
        tr = n.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        rows.append((n.t - ts, n.bx,
                     tr.transform.translation.x, tr.transform.translation.z))
    except Exception:
        pass
    if n.t - ts > 1.3:
        break
rclpy.shutdown()

print('%6s %8s %8s %8s %9s' % ('t_sim', 'body', 'foot', 'z', 'rel'))
for r in rows[::4]:
    print('%6.2f %8.3f %8.3f %8.3f %9.3f' % (r[0], r[1], r[2], r[3], r[2] - r[1]))

if len(rows) > 8:
    db = rows[-1][1] - rows[0][1]
    dt = rows[-1][0] - rows[0][0]
    print('\n机身位移 %.3f m / %.2f s = %.2f m/s' % (db, dt, db / dt))
