#!/usr/bin/env python3
"""Periodic Gazebo experiment. Same task/result protocol as joint.py."""
import json
import os
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data as sensor
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from PIL import Image as Bitmap

from joint import Runner, DispatchNode, Audit, packet, stamp
from cycle_model import experiment, path_for, complete, boundary, next_wake, HOME
from plant_survey import PlantSurvey
from plant_archive import PlantArchive
from ab_patrol import Patrol


class RepeatedRunner(Runner):
    def __init__(self):
        super().__init__()
        self.root = self.archive.path
        self.visit = None
        self.camera_slots = set()
        for side in ('west','east'):
            self.create_subscription(Image, f'/{side}/image_raw',
                                     lambda msg, side=side: self.watch(msg, side), sensor)
        self.gait = (self.root/'joints.jsonl').open('w')
        self.first = self.last_joint = None

    def joint(self, msg):
        super().joint(msg)
        t = stamp(msg)
        if self.first is None:
            self.first = t
            print(json.dumps(dict(names=list(msg.name))), file=self.gait)
        if t-self.first < 55 and (self.last_joint is None or t-self.last_joint >= .019):
            self.last_joint = t
            print(json.dumps(dict(t=t, q=[round(v, 6) for v in msg.position])), file=self.gait)

    def watch(self, msg, side):
        if not self.active or not self.poses or msg.encoding not in ('rgb8', 'bgr8'):
            return
        x,y = self.poses[-1][1][:2]
        dx = x-(-11 if side=='west' else 11.5)
        if abs(dx)>3.8 or abs(y)>2.1:
            return
        t = stamp(msg)
        key = (side, self.seq, int(t//1.7))
        if key in self.camera_slots:
            return
        self.camera_slots.add(key)
        raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height,msg.step)
        rgb = raw[:,:3*msg.width].reshape(msg.height,msg.width,3)
        if msg.encoding == 'bgr8':
            rgb = rgb[:,:,::-1]
        Bitmap.fromarray(rgb).save(self.root/f'{side}-{self.seq:02}-{t:.3f}.jpg', quality=93)

    def assign(self, msg):
        old = self.seq
        super().assign(msg)
        if self.seq == old:
            return
        self.survey = PlantSurvey()
        self.docked = False
        self.dock_since = self.completed_at = self.hold = None
        self.archive = PlantArchive(self.root)
        self.visit = self.archive.path
        print(packet(dict(seq=self.seq, archive=self.visit.name)).data, file=self.log)

    def control(self):
        current = self.active
        super().control()
        if current and not self.active:
            if not self.docked and self.index == len(self.path):
                Patrol.publish_state(self)
            survey = self.survey
            result = dict(seq=self.seq, area=current, t=self.now(), frames=survey.frames,
                          readings=survey.readings, acid=survey.percentages(), **survey.results())
            print(packet(result).data, file=self.log)
            self.docked = True  # Freeze this visit's evidence until a new assignment.

    def publish_state(self):
        if self.active:
            Patrol.publish_state(self)


class Periodic(DispatchNode):
    def __init__(self, directory, case):
        super().__init__(directory)
        self.m = experiment(case)
        self.s = self.m.ga
        self.events = list(self.s.events)
        self.queue = []
        self.expected = self.rest = None
        self.wake = 0
        self.case = case
        self.inflight = 0

    def tick(self):
        if self.done:
            return
        if self.epoch is None:
            if not self.tasks.get_subscription_count() or not self.sources.get_subscription_count():
                return
            self.epoch = self.now()
            self.record(case=self.case, window=self.s.c['duration_s'], battery=self.s.bat)
        elapsed = self.now()-self.epoch
        while self.events and self.events[0]['at'] <= elapsed:
            self.inflight += 1
            self.sources.publish(packet(self.events.pop(0)))
        if self.expected or self.inflight or elapsed < self.wake:
            return
        self.s.now = elapsed
        if self.rest:
            if self.rest == 'charge':
                self.s.bat = 100.
            self.record(resume=self.rest, battery=self.s.bat)
            self.rest = None
        self.next_task()

    def event(self, msg):
        e = json.loads(msg.data)
        self.inflight = max(0, self.inflight-1)
        self.record(received=e)
        if e['kind'] == 'safety':
            self.abort('Safety stop')
            return
        self.queue.append(e)
        if self.rest == 'wait':
            self.wake = 0

    def next_task(self):
        s = self.s
        try:
            order, trace = boundary(s, self.queue, self.record)
        except ValueError as error:
            self.abort(str(error))
            return
        jobs = getattr(s, 'jobs', [])
        if not order and s.now >= s.c['duration_s']:
            self.record(done=True, pos=s.pos, battery=s.bat, pending=sorted(s.pending), jobs=jobs)
            self.done = True
            return
        if not order or order[0] == s.pos == HOME:
            if s.pos != HOME:
                self.abort('Unexpected idle away from dock')
                return
            self.rest = 'charge' if order else 'wait'
            self.wake = s.now+s.c['charge_s'] if order else next_wake(s)
            self.record(rest=self.rest, until=self.wake, battery=s.bat, jobs=jobs)
            return
        target = order[0]
        self.expected = target
        self.seq += 1
        path = path_for(self.m, target)
        self.record(seq=self.seq, origin=s.pos, order=order, before=s.previous, points=len(path),
                    battery=s.bat, jobs=jobs, convergence=trace,
                    deadline=s.deadline(target) if target != HOME else None,
                    required=s.required(target))
        s.previous = [i for i in order[1:] if i != HOME]
        self.tasks.publish(packet(dict(seq=self.seq, area=target, path=path)))

    def feedback(self, msg):
        data = json.loads(msg.data)
        if data['seq'] != self.seq or data['area'] != self.expected:
            return
        if not data['success'] or (self.expected == HOME and not data['docked']):
            self.abort('No progress or docking failed')
            return
        complete(self.s, self.expected, data['meters'], data['t']-self.epoch)
        self.record(result=data, battery=self.s.bat, jobs=getattr(self.s,'jobs', []))
        self.expected = None


def main():
    rclpy.init()
    robot = RepeatedRunner()
    if not robot.get_parameter('use_sim_time').value or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Isolated Gazebo clock required')
    dispatch = Periodic(robot.root, os.environ.get('B2_CASE','scored'))
    audit = Audit(robot.root)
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
        robot.gait.close()
        for node in nodes:
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
