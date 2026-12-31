"""Marked crossing on the east-west road. Observe a departure before entering."""
from collections import deque
import numpy as np
from avoidance import clusters, rotation


class Crossing:
    def __init__(self, x):
        self.x = x
        self.track = deque()
        self.wait = False
        self.released = False
        self.direction = 0

    def update(self, t, pose, goal, points):
        x, y = pose[:2]
        sign = 1 if goal[0] > x else -1
        ahead = sign*(self.x-x)
        if (goal[5] not in ('road', 'transit') or abs(y) > .30 or abs(goal[1]) > .12
                or sign*(goal[0]-self.x) < 1.2 or ahead < 0 or ahead > 4):
            self.__init__(self.x)
            return
        if sign != self.direction:
            self.__init__(self.x)
            self.direction = sign
        if self.released:
            return
        if ahead <= 2.22:
            self.wait = True
        if not self.wait:
            return
        # A parked vehicle can start moving after the robot has entered the lane.
        # This trial has a single shuttle, with >=6 s dwell after each crossing.
        world = points @ rotation(pose[2]).T+[x, y]
        near = [p for p, size in clusters(world)
                if abs(p[0]-self.x) < .55 and abs(p[1]) < 2.4 and .28 < np.linalg.norm(size) < .9]
        while self.track and t-self.track[0][0] > .8:
            self.track.popleft()
        if len(near) != 1:
            self.track.clear()
            return
        lateral = float(near[0][1])
        self.track.append((t, lateral))
        dt = t-self.track[0][0]
        if dt >= .45 and len(self.track) >= 4:
            speed = (abs(lateral)-abs(self.track[0][1]))/dt
            if 1.23 < abs(lateral) < 1.86 and .38 < speed < .93:
                self.wait = False
                self.released = True
                return dict(offset=lateral, outward_mps=speed)
