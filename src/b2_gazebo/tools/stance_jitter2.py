#!/usr/bin/env python3
"""用"足端世界速度"判断支撑：速度<0.05m/s 且贴地 → 支撑，统计游程与漂移。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

rows = []


class S(Node):
    def __init__(self):
        super().__init__('st2')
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
    if n.t - ts > 5.0:
        break
rclpy.shutdown()

if len(rows) < 50:
    print('样本不足', len(rows))
else:
    zmin = min(r[2] for r in rows)
    still = []
    for (t1, x1, z1), (t2, x2, z2) in zip(rows, rows[1:]):
        v = abs(x2 - x1) / max(t2 - t1, 1e-6)
        still.append((t2, x2, v, z2))
    thr = zmin + 0.012
    segs, cur = [], []
    for t, x, v, z in still:
        if v < 0.05 and z < thr:
            cur.append((t, x))
        else:
            if len(cur) >= 15:
                segs.append(cur)
            cur = []
    if len(cur) >= 15:
        segs.append(cur)
    print('疑似支撑段:', len(segs))
    for s in segs[:5]:
        xs = [p[1] for p in s]
        print('  时长 %.2f s  x 范围 %.4f m  漂移 %+.4f m'
              % (s[-1][0] - s[0][0], max(xs) - min(xs), xs[-1] - xs[0]))
    vs = [v for _, _, v, _ in still]
    slow = sum(1 for v in vs if v < 0.05)
    print('速度<0.05 的样本占比: %.0f%%' % (100.0 * slow / len(vs)))
