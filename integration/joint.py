#!/usr/bin/env python3
"""One-round ROS 2 factory trial, with scheduling decisions at zone exits."""
import json
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data as sensor
from sensor_msgs.msg import LaserScan
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml

from mission import Mission, HOME, MAP, wp
from ab_patrol import Patrol
from ab_geometry import stamp
from bypass import Bypass
from crossing import Crossing


def packet(data):
    return String(data=json.dumps(data, ensure_ascii=False, allow_nan=False))


class Runner(Patrol):
    def __init__(self):
        super().__init__()
        if not self.archive or not self.full:
            raise ValueError('Require task:=FULL and record_dir')
        self.path = []
        self.active = None
        self.seq = 0
        self.bypass = Bypass(self.clearance)
        self.crossing = Crossing(11.5)
        meta = yaml.safe_load((MAP/'coverage_plant_lio.yaml').read_text())
        self.origin = np.array(meta['origin'][:2])
        self.res = meta['resolution']
        grid = np.asarray(Image.open(MAP/meta['image']))[::-1]
        self.edt = distance_transform_edt(grid > 230)*self.res
        self.result = self.create_publisher(String, '/mission/result', 10)
        self.create_subscription(String, '/mission/task', self.assign, 10)
        self.create_subscription(LaserScan, '/scan', self.scan, sensor)
        self.create_subscription(String, '/mission/halt', self.halt, 10)
        self.stopped = False
        self.log = (self.archive.path/'execution.jsonl').open('w', buffering=1)

    def clearance(self, points):
        x, y = np.floor((points-self.origin)/self.res).astype(int).T
        return (min(x) >= 0 and max(x) < self.edt.shape[1] and min(y) >= 0
                and max(y) < self.edt.shape[0] and self.edt[y, x].min() >= .9)

    def halt(self, _):
        self.stopped = True
        self.cmd.publish(Twist())

    def assign(self, msg):
        data = json.loads(msg.data)
        if self.stopped or self.active or data['seq'] != self.seq+1:
            return
        self.seq, self.active = data['seq'], data['area']
        self.path, self.index = data['path'], 0
        self.begin_m = self.distance
        self.progress = (self.now(), self.distance, 0)
        print(packet(dict(t=self.now(), accepted=data)).data, file=self.log)

    def scan(self, msg):
        if not self.active or self.stopped or self.index >= len(self.path) or not self.poses:
            return
        t = stamp(msg)
        ts, pose = min(self.poses, key=lambda p: abs(p[0]-t))
        if abs(t-ts) > .08 or self.now()-t > .35:
            return
        ranges = np.asarray(msg.ranges)
        idx = np.flatnonzero((ranges >= msg.range_min) & (ranges <= min(8., msg.range_max)))
        a = msg.angle_min + idx*msg.angle_increment
        points = np.column_stack((ranges[idx]*np.cos(a)+.342, ranges[idx]*np.sin(a)))
        waiting = self.crossing.wait
        goal = self.path[self.index]
        release = self.crossing.update(t, pose, goal, points)
        if waiting != self.crossing.wait:
            print(packet(dict(t=t, crossing='wait' if self.crossing.wait else 'release',
                              pose=pose, observation=release)).data, file=self.log)
        via = self.bypass.update(t, pose, goal, points)
        if via:
            self.path[self.index:self.index] = [wp(p, 'bypass') for p in via]
            print(packet(dict(t=t, bypass=via, pose=pose)).data, file=self.log)

    def publish_state(self):
        if self.active or self.docked:
            super().publish_state()

    def control(self):
        if not self.active or self.stopped:
            self.cmd.publish(Twist())
            return
        if self.crossing.wait:
            self.cmd.publish(Twist())
        else:
            super().control()
        t, m, k = self.progress
        if self.index != k or self.distance-m > .08:
            self.progress = (self.now(), self.distance, self.index)
        elif self.now()-t > 40:
            self.halt(None)
        if self.index == len(self.path) or self.stopped:
            self.cmd.publish(Twist())
            if self.docked:
                self.publish_state()
                np.savez_compressed(self.archive.path/'samples.npz', **self.survey.logged,
                                    acid=self.survey.seen, road_xy=self.survey.roads)
            self.result.publish(packet(dict(seq=self.seq, area=self.active,
                t=self.now(), meters=self.distance-self.begin_m, pose=self.poses[-1][1],
                success=not self.stopped, docked=self.docked)))
            self.active = None


class DispatchNode(Node):
    def __init__(self, directory):
        super().__init__('plant_dispatch')
        self.m = Mission()
        self.s = self.m.ga
        self.events = list(self.s.events)
        self.tasks = self.create_publisher(String, '/mission/task', 10)
        self.sources = self.create_publisher(String, '/mission/event', 10)
        self.stop = self.create_publisher(String, '/mission/halt', 10)
        self.create_subscription(String, '/mission/result', self.feedback, 10)
        self.create_subscription(String, '/mission/event', self.event, 10)
        self.seq = 0
        self.epoch = None
        self.done = False
        self.out = (directory/'schedule.jsonl').open('w', encoding='utf-8', buffering=1)
        self.create_timer(.1, self.tick)

    def record(self, **data):
        line = packet(dict(t=self.now(), **data)).data
        print(line, file=self.out)
        print(line[:300], flush=True)

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def tick(self):
        if self.epoch is None:
            if not self.tasks.get_subscription_count() or not self.sources.get_subscription_count():
                return
            self.epoch = self.now()
            self.next_task()
        while self.events and self.now()-self.epoch >= self.events[0]['at']:
            self.sources.publish(packet(self.events.pop(0)))

    def event(self, msg):
        e = json.loads(msg.data)
        self.s.now = self.now()-self.epoch
        e.setdefault('at', self.s.now)
        if e.get('kind') in self.s.policy['constraints']:
            self.abort('State change requires operator intervention')
            return
        self.s.change(e)
        self.record(event=e, job=self.s.current)
        if self.s.reason:
            self.abort(self.s.reason)

    def abort(self, reason):
        self.record(abort=reason)
        self.stop.publish(packet(dict(reason=reason)))
        self.done = True

    def next_task(self):
        s = self.s
        order, trace = s.plan()
        if not order:
            self.abort('No feasible plan')
            return
        self.seq += 1
        self.expected = order[0]
        path = self.m.route(self.expected)
        self.record(seq=self.seq, before=s.previous, order=order, points=len(path),
                    battery=s.bat, jobs=s.jobs, convergence=trace)
        s.previous = order[1:]
        self.tasks.publish(packet(dict(seq=self.seq, area=self.expected, path=path)))

    def feedback(self, msg):
        data = json.loads(msg.data)
        if data['seq'] != self.seq or data['area'] != self.expected:
            return
        if not data['success']:
            self.abort('No progress for 40 simulation seconds')
            return
        self.m.finish(self.expected, data['meters'], data['t']-self.epoch)
        self.record(result=data, battery=self.s.bat, jobs=self.s.jobs)
        if self.expected == HOME:
            self.done = True
            self.record(docked=data['docked'], pending=sorted(self.s.pending))
        else:
            self.next_task()


class Audit(Node):
    """Ground truth stays here. No publisher and no inputs to navigation."""
    def __init__(self, directory):
        super().__init__('plant_audit')
        self.raw = self.safe = Twist()
        self.out = (directory/'motion.tsv').open('w', buffering=1)
        print('t\tx\ty\tyaw\tcart_x\tcart_y\tbox_x\tbox_y\tv\tw\tsafe_v\tsafe_w', file=self.out)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.observe, sensor)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self,'raw',m), sensor)
        self.create_subscription(Twist, '/cmd_vel_safe', lambda m: setattr(self,'safe',m), sensor)

    def observe(self, msg):
        if 'b2' not in msg.name:
            return
        dog, cart, box = [msg.pose[msg.name.index(k)] for k in ('b2','crossing_cart','new_crate')]
        q = dog.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        values = [self.get_clock().now().nanoseconds/1e9, dog.position.x, dog.position.y, yaw,
                  cart.position.x, cart.position.y, box.position.x, box.position.y,
                  self.raw.linear.x, self.raw.angular.z, self.safe.linear.x, self.safe.angular.z]
        print(*(f'{v:.4f}' for v in values), sep='\t', file=self.out)


def main():
    rclpy.init()
    robot = Runner()
    if not robot.get_parameter('use_sim_time').value or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Run in isolated local Gazebo with simulation time')
    directory = robot.archive.path
    dispatch = DispatchNode(directory)
    audit = Audit(directory)
    executor = SingleThreadedExecutor()
    nodes = [robot, dispatch, audit]
    for node in nodes:
        executor.add_node(node)
    try:
        while rclpy.ok() and not dispatch.done:
            executor.spin_once(timeout_sec=.5)
    finally:
        if rclpy.ok():
            robot.cmd.publish(Twist())
        for node in nodes:
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
