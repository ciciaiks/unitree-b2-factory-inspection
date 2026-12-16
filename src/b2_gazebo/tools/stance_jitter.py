#!/usr/bin/env python3
"""测量支撑期足端世界 x 的抖动/漂移：输出每段支撑的 x 范围(m)和时长(s)。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

rows = []


class S(Node):
    def __init__(self):
        super().__init__('st')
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
    rclpy.spin_once(n, timeout_sec=0.002)
    if n.t is None:
        continue
    try:
        tr = n.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        rows.append((n.t - ts, tr.transform.translation.x, tr.transform.translation.z))
    except Exception:
        pass
    if n.t - ts > 4.0:
        break
rclpy.shutdown()

# 找局部 z 最低值作为地面
if len(rows) < 50:
    print('样本不足', len(rows))
else:
    zmin = min(r[2] for r in rows)
    thr = zmin + 0.02
    segs, cur = [], []
    for r in rows:
        if r[2] < thr:
            cur.append(r)
        else:
            if len(cur) >= 10:
                segs.append(cur)
            cur = []
    if len(cur) >= 10:
        segs.append(cur)
    print('支撑段数:', len(segs))
    for s in segs[:6]:
        xs = [p[1] for p in s]
        print('  时长 %.2f s  x 范围 %.4f m  平均漂移 %+.4f m'
              % (s[-1][0] - s[0][0], max(xs) - min(xs), xs[-1] - xs[0]))
