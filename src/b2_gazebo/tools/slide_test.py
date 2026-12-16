#!/usr/bin/env python3
"""精确测量：持续前进时，支撑脚在世界系是否静止。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

dat = []


class S(Node):
    def __init__(self):
        super().__init__('slide')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.body = None
        self.create_subscription(Odometry, '/odom', self.o, 10)

    def o(self, m):
        self.body = (m.pose.pose.position.x, m.twist.twist.linear.x)

    def run(self, dur=5.0):
        t0 = time.time()
        while time.time() - t0 < dur:
            rclpy.spin_once(self, timeout_sec=0.01)
            try:
                tr = self.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
                if self.body:
                    dat.append((time.time(), self.body[0], self.body[1],
                                tr.transform.translation.x, tr.transform.translation.z))
            except Exception:
                pass
            time.sleep(0.02)


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
n.run(5.0)
rclpy.shutdown()

if len(dat) < 20:
    print('数据不足', len(dat))
else:
    body_v = [d[2] for d in dat]
    print('机身速度: 平均 %.3f m/s' % (sum(body_v) / len(body_v)))
    stance = [d for d in dat if d[4] < 0.05]
    swing = [d for d in dat if d[4] >= 0.05]
    print('支撑样本 %d, 摆动样本 %d' % (len(stance), len(swing)))
    if len(stance) > 5:
        # 找连续支撑段，计算段内足端世界 x 漂移
        segs = []
        cur = [stance[0]]
        for a, b in zip(stance, stance[1:]):
            if b[0] - a[0] < 0.08:
                cur.append(b)
            else:
                segs.append(cur)
                cur = [b]
        segs.append(cur)
        segs = [s for s in segs if len(s) >= 5]
        print('支撑段数:', len(segs))
        for s in segs[:6]:
            dx = s[-1][3] - s[0][3]
            dt = s[-1][0] - s[0][0]
            print('  段长 %.2f s  足端世界位移 %+.3f m  (%.2f m/s)' % (dt, dx, dx / dt if dt else 0))
