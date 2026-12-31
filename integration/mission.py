"""Map-bound one-round mission. No ROS imports needed for preflight tests."""
import json
import math
import os
from pathlib import Path
import sys
from dataclasses import replace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'offline_ga'))
sys.path.insert(0, str(ROOT/'src/b2_gazebo/scripts'))
from scored import ScoredDispatch, read_policy, load_roads
from dynamic import load, HOME

MAP = Path(os.environ.get('B2_PRIOR_DIR', ROOT/'docs/lio_plant'))
ROAD = [(-27, 0), (27, 0), (0, 0), (0, 20.3), (0, -20.3),
        (0, 0), (-5.4, 0), (-5.4, -4.1), (-5.4, -5.6)]


def wp(point, phase='transit'):
    return [*point, 0, 0, 0, phase]


def length(points):
    return sum(math.dist(p[:2], q[:2]) for p, q in zip(points, points[1:]))


def corners(points):
    # Keep every change of grid direction. Remove only collinear cells.
    result = [points[0]]
    for a, b, c in zip(points, points[1:], points[2:]):
        if math.dist(a, b)+math.dist(b, c) > math.dist(a, c)+1e-7:
            result.append(b)
    return result + [points[-1]]


class Mission:
    def __init__(self):
        c, zones, _ = load(plant=True)
        grid = json.loads((MAP/'transfers.json').read_text())
        self.paths = grid['paths']
        roads = load_roads(MAP/'transfers.csv', zones)
        if (grid['world_to_map'] != [0, 0, 0] or grid['radius'] < .8 or not
                (grid['grid_candidate'] and grid['candidate'] and grid['all_transfers'])):
            raise ValueError('Invalid map or fixed route')
        for (a, b), meters in roads.items():
            path = self.paths[a+'-'+b]
            start = zones[a].exit if a in zones else c['base']
            end = zones[b].entry if b in zones else c['base']
            if (abs(length(path)-meters) > .01 or math.dist(start, path[0]) > .01
                    or math.dist(end, path[-1]) > .01):
                raise ValueError(f'Map mismatch {a} -> {b}')
        self.inside = {i: [] for i in zones}
        for p in json.loads((MAP/'candidate.json').read_text()):
            area = p[5].removeprefix('exit ').split('-')[0]
            if area in zones:
                self.inside[area].append(p)
        for area, z in zones.items():
            steps = self.inside[area]
            meters = length([z.entry]+steps)
            reference = grid['segments'][area]
            if (math.dist(steps[-1][:2], z.exit) > .01 or len(steps)+1 != len(reference)
                    or any(math.dist(p[:2], q) > .001 for p, q in zip([z.entry]+steps, reference))):
                raise ValueError(f'Check {area} route {meters}')
            factor = meters/z.meters
            zones[area] = replace(z, meters=meters, seconds=z.seconds*factor, energy=z.energy*factor)
        policy = read_policy()
        policy['events'] = json.loads((ROOT/'integration/events.json').read_text(encoding='utf-8-sig'))
        self.ga = ScoredDispatch(c, zones, roads, policy)

    def route(self, area):
        s = self.ga
        if area == HOME and not s.pending:
            approach = corners(self.paths[s.pos+'-A'])[1:] if s.pos != 'A' else []
            steps = [wp(p) for p in approach]+[wp(p, 'road') for p in ROAD[:-1]]+[wp(ROAD[-1], 'dock')]
            if s.bat-s.rate*s.factor*(length([s.zones[s.pos].exit]+steps)+10) >= s.reserve:
                return steps
        points = corners(self.paths[s.pos+'-'+area])[1:]
        transfer = [wp(p) for p in points]
        if area == HOME:
            transfer[-1][-1] = 'dock'
        return transfer + self.inside.get(area, [])

    def finish(self, area, meters, now):
        s = self.ga
        s.pos, s.now = area, now
        if area == HOME:
            s.bat -= meters*s.rate
            return
        zone = s.zones[area]
        s.bat -= max(0, meters-zone.meters)*s.rate + zone.energy
        s.pending.discard(area)
        s.due[area] = now+zone.period
        for job in s.outstanding(area):
            late = job['deadline'] is not None and now > job['deadline']
            job.update(finish=now, status='超时完成' if late else '完成')
