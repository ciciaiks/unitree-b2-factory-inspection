#!/usr/bin/env python3
"""从指令序列估算步态周期（大腿中值穿越），判断是否与期望一致。"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

vals = []


class S(Node):
    def __init__(self):
        super().__init__('period')
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands', self.c, 10)
        self.t = None
    def c(self, m):
        if len(m.data) >= 12:
            vals.append((time.time(), list(m.data)))


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 8.0:
    rclpy.spin_once(n, timeout_sec=0.005)
rclpy.shutdown()

if len(vals) < 50:
    print('样本不足', len(vals))
else:
    th = [v[1] for _, v in vals]
    lo, hi = min(th), max(th)
    mid = (lo + hi) / 2
    ts = []
    for i in range(1, len(th)):
        if (th[i - 1] - mid) * (th[i] - mid) < 0:
            ts.append(vals[i][0])
    if len(ts) >= 3:
        d = [b - a for a, b in zip(ts, ts[1:])]
        avg = sum(d) / len(d)
        print('大腿穿越：%d 次，平均半周期 %.3f s → 周期 %.3f s → 频率 %.2f Hz'
              % (len(ts), avg, avg * 2, 1.0 / (avg * 2)))
    else:
        print('穿越次数太少', len(ts), '振幅 %.3f' % (hi - lo))
