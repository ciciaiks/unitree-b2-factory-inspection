#!/usr/bin/env python3
"""检查：1) 恢复瞬间（t≈6s）的跳变  2) 转弯时髋关节（外摆）是否在动"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist

rows = []


class S(Node):
    def __init__(self):
        super().__init__('dots')
        self.create_subscription(Float64MultiArray,
                                 '/forward_position_controller/commands', self.c, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def c(self, m):
        if len(m.data) >= 12:
            rows.append((time.time(), list(m.data)))


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 1.0:
    rclpy.spin_once(n, timeout_sec=0.02)

tw = Twist()
tw.linear.x = 0.3
t_start = time.time()
while time.time() - t_start < 3.0:
    n.pub.publish(tw)
    rclpy.spin_once(n, timeout_sec=0.02)
stop = Twist()
t_stop = time.time()
while time.time() - t_stop < 2.0:
    n.pub.publish(stop)
    rclpy.spin_once(n, timeout_sec=0.02)
t_resume = time.time()
while time.time() - t_resume < 3.0:
    n.pub.publish(tw)
    rclpy.spin_once(n, timeout_sec=0.02)

# 恢复附近的最大跳变
seg = [(t, v) for t, v in rows if 1.0 <= t - rows[0][0] <= 8.0]
worst = 0.0
when = 0
for (t1, a), (t2, b) in zip(seg, seg[1:]):
    d = max(abs(x - y) for x, y in zip(a, b))
    if d > worst:
        worst = d
        when = t2 - rows[0][0]
print('全段最大跳变 %.3f rad (t=%.2f)' % (worst, when))
for t, v in rows:
    dt = t - rows[0][0]
    if abs(dt - (t_resume - rows[0][0])) < 0.15:
        print('恢复点附近 FL 髋=%.3f 大腿=%.3f 小腿=%.3f' % (v[0], v[1], v[2]))

# 转弯段
stop2 = Twist()
while True:
    n.pub.publish(stop2)
    rclpy.spin_once(n, timeout_sec=0.02)
    if time.time() - t_resume > 3.2:
        break
hw = []
twz = Twist()
twz.angular.z = 0.6
t0 = time.time()
while time.time() - t0 < 4.0:
    n.pub.publish(twz)
    rclpy.spin_once(n, timeout_sec=0.02)
    if len(rows) > 0:
        hw.append(rows[-1][1][0])
rclpy.shutdown()
if hw:
    print('转弯时 FL 髋关节范围: %.3f .. %.3f (幅值 %.3f rad)'
          % (min(hw), max(hw), max(hw) - min(hw)))
