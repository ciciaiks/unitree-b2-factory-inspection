#!/usr/bin/env python3
"""测量支撑期足端世界滑移速度（自动标定步幅用）。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

rows = []


class S(Node):
    def __init__(self):
        super().__init__('slip')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.t = None
        self.create_subscription(Odometry, '/odom', self.o, 10)

    def o(self, m):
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
        rows.append((n.t - ts, tr.transform.translation.x, tr.transform.translation.z))
    except Exception:
        pass
    if n.t - ts > 1.5:
        break
rclpy.shutdown()

# 支撑段：z < 0.03，取连续段，算足端 x 的平均斜率（滑移速度）
segs, cur = [], []
for r in rows:
    if r[2] < 0.03:
        cur.append(r)
    else:
        if len(cur) > 6:
            segs.append(cur)
        cur = []
if len(cur) > 6:
    segs.append(cur)

slips = []
for sg in segs:
    dt = sg[-1][0] - sg[0][0]
    if dt > 0.05:
        slips.append((sg[-1][1] - sg[0][1]) / dt)
if slips:
    slips.sort()
    med = slips[len(slips) // 2]
    print('支撑段 %d 个，滑移速度中位数 %+.3f m/s（0 最好，负=往后拖）' % (len(slips), med))
else:
    print('未采到支撑段')
