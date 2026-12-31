"""Periodic Windows experiments with map-based travel and ROS feedback."""
from dataclasses import replace
import json
from mission import Mission, MAP, HOME, corners, wp
from dynamic import Dispatch, load
from scored import ScoredDispatch, read_policy


def experiment(case):
    """Match Windows scoring coefficients. Both ROS cases use measured paths."""
    m = Mission()
    c, z, _ = load(plant=True)
    grid = json.loads((MAP/'transfers.json').read_text())
    for key, delta in grid['delta_m'].items():
        b = z[key]
        scale = (b.meters+delta)/b.meters
        z[key] = replace(b, meters=b.meters+delta, seconds=b.seconds*scale, energy=b.energy*scale)
    if case == 'scored':
        m.ga = ScoredDispatch(c, z, m.ga.roads, read_policy())
    elif case == 'plant':
        m.ga = Dispatch(c, z, m.ga.roads)
    else:
        raise ValueError(case)
    return m


def connector(m, target):
    """Use the live crossing stop line on every westbound approach.

    Never stop on the crate or cut diagonally across the marked crossing.
    These trial-specific connectors affect actual distance, not the prior.
    """
    source = m.ga.pos
    p = corners(m.paths[source+'-'+target])
    if (source, target) in [('B', HOME), ('C', HOME), ('B', 'D')]:
        p = [p[0], (7.8, 0.), *p[3:]]
    if (source, target) == ('A', 'D'):
        p = [p[0], (-14., 0.), (-11.75, -1.65), (-9.5, -1.65), *p[3:]]
    return p


def path_for(m, target):
    route = [wp(point) for point in connector(m, target)[1:]]
    if target == HOME:
        route[-1][-1] = 'dock'
    return route + m.inside.get(target, [])


def complete(s, area, meters, time):
    # Keep the Windows service model, replace transfer + service duration by
    # measured elapsed time and price excess travel at the transfer rate.
    s.pos, s.now = area, time
    if area == HOME:
        s.bat -= meters*s.rate
        return
    z = s.zones[area]
    s.bat -= z.energy + max(0, meters-z.meters)*s.rate
    s.pending.discard(area)
    s.urgent.pop(area, None)
    s.due[area] = time+z.period
    if isinstance(s, ScoredDispatch):
        for job in s.outstanding(area):
            late = job['deadline'] is not None and time > job['deadline']
            job.update(finish=time, status='超时完成' if late else '完成')


def boundary(s, queue, log):
    """Equivalent to Dispatch.run at an action boundary; consume received events only."""
    stop = s.c['duration_s']
    released = [i for i in s.release() if s.due[i]-s.zones[i].lead < stop]
    order, history = s.plan()
    if released:
        s.pending.update(released)
        before = order
        order, history = s.plan()
        log(release=released, before=before, after=order)
    while queue:
        e = queue.pop(0)
        before, old = order, s.bat
        title = s.change(e)
        order, history = s.plan()
        log(applied=e, title=title, before=before, after=order, old=old, battery=s.bat,
            closed=sorted(s.closed), blocked=sorted(s.blocked))
    if s.pos != HOME and s.bat < s.required(s.pos)-1e-8:
        raise ValueError('Return reserve violation or unreachable base')
    if s.reason:
        raise ValueError(s.reason)
    if s.now >= stop:
        return ([HOME] if s.pos != HOME else []), []
    return order, history


def next_wake(s):
    return min([s.c['duration_s']]+s.extra_wakeups()+
               [s.due[i]-z.lead for i,z in s.zones.items() if i not in s.pending])
