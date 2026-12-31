"""Limited scan-based lane change on the wide east-west inspection road."""
import math
import numpy as np
from avoidance import rotation, clusters


class Bypass:
    def __init__(self, clearance):
        self.clearance = clearance
        self.track = None

    def update(self, t, pose, goal, points):
        x, y, yaw = pose[:3]
        sign = 1 if goal[0] > x else -1
        if (goal[5] not in ('transit', 'road') or abs(y) > .22 or abs(goal[1]) > .12
                or sign*math.cos(yaw) < .99 or abs(goal[0]-x) < 5):
            self.track = None
            return
        world = points @ rotation(yaw).T + [x, y]
        for center, size in clusters(world):
            d = sign*(center[0]-x)
            if not (2.1 < d < 5 and abs(center[1]) < .46 and .35 < size[1] < 1.15):
                continue
            if (not self.track or t-self.track[1] > .32
                    or np.linalg.norm(center-self.track[2]) > .11):
                self.track = [t, t, center]
            self.track[1] = t
            if t-self.track[0] < 1.05:
                return
            self.track = None
            cx = float(center[0]) + sign*.35
            if sign*(goal[0]-cx) < 3.6:
                return
            for offset in (1.65, -1.65):
                route = [(cx-sign*1.75, offset), (cx+sign*1.75, offset), (cx+sign*3.5, 0.)]
                samples = np.vstack([np.linspace(a, b, 100)
                                     for a, b in zip([(x,y)]+route, route)])
                if self.clearance(samples) and all(
                        np.min(np.linalg.norm(world-p, axis=1)) > .83 for p in samples):
                    return route
            return
        self.track = None
