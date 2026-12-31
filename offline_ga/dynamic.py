"""Discrete-event area dispatch. Times are simulation seconds, energy in percentage points."""
import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass

from scheduler import HOME, START, ROOT, OUT, check, number, read, solve


@dataclass(frozen=True)
class Zone:
    name: str
    entry: tuple
    exit: tuple
    meters: float
    seconds: float
    energy: float
    weight: float
    period: float
    lead: float
    due: float


def load(stress=False,plant=False):
    c = json.loads((ROOT / 'dynamic.json').read_text(encoding='utf-8-sig'))
    for k in ('duration_s','speed_mps','transfer_pct_per_m','charge_s'):
        check(number(c[k]) > 0, k)
    check(0 <= c['reserve_pct'] <= c['low_pct'] < 100 and 0 <= c['battery_pct'] <= 100
          and number(c['return_factor']) >= 1, '检查返程及电量参数')
    check(all(type(c[k]) is int and c[k] >= v for k,v in [('population',5),('generations',1)])
          and all(0 <= c[k] <= 1 for k in ('mutation','crossover')), '遗传参数无效')
    base = tuple(map(number,c['base']))
    check(len(base) == 2,'充电桩坐标')
    zones = {}
    for r in read('stress_zones.csv' if stress else 'zones.csv'):
        i = r['id'].strip()
        check(i.isalnum() and i not in (START, HOME) and i not in zones, f'无效或重复编号 {i}')
        z = Zone(r['name'],(number(r['in_x']),number(r['in_y'])),
                 (number(r['out_x']),number(r['out_y'])),
                 *(number(r[k]) for k in ('inside_m','service_s','energy_pct','priority',
                                         'period_s','lead_s','first_due_s')))
        check(z.meters >= math.dist(z.entry,z.exit) and min(z.seconds,z.energy,z.weight,z.due)>0
              and 0 < z.lead < z.period, f'检查厂区 {i} 的成本或周期')
        zones[i] = z
    check(zones, '厂区列表为空')
    if plant:
        c['events'] = json.loads((ROOT/'plant_events.json').read_text(encoding='utf-8-sig'))
        check(set('ABCD') <= zones.keys(),'四厂区演示需要 A–D')
    exits = {HOME:base, **{i:z.exit for i,z in zones.items()}}
    entries = {HOME:base, **{i:z.entry for i,z in zones.items()}}
    roads = {(i,j):sum(abs(a-b) for a,b in zip(p,q))
             for i,p in exits.items() for j,q in entries.items()}
    seen = set()
    for r in read('roads.csv'):
        k = i,j = r['from'],r['to']
        check(k in roads and k not in seen and k != (HOME,HOME), f'未知或重复道路 {k}')
        seen.add(k)
        val = r['distance_m'].strip()
        m = math.inf if val.upper() == 'X' else number(val)
        check(m >= math.dist(exits[i],entries[j]), f'{k} 距离小于直线距离')
        roads[k] = m
    if plant:
        zones = {i:zones[i] for i in 'ABCD'}
        roads = {k:v for k,v in roads.items() if set(k) <= zones.keys() | {HOME}}
    for e in c['events']:
        k = e['kind']
        check(0 <= number(e['at']) < c['duration_s'], '事件时间须在仿真期内')
        if k in ('open','close','urgent'):
            check(e['zone'] in zones, '未知区域')
            if k == 'urgent':
                check(number(e['within_s'])>0,'指定紧急任务时限')
        elif k in ('block','unblock'):
            check((e['from'],e['to']) in roads and e['from'] != e['to'],'未知道路')
        else:
            check(k == 'battery' and 0 <= number(e['pct']) <= 100, '未知事件或电量异常')
    return c,zones,roads


class Dispatch:
    def __init__(self, config, zones, roads):
        self.c, self.zones, self.roads = config,zones,roads
        self.now, self.pos, self.bat = 0.,HOME,config['battery_pct']
        self.events = sorted(config['events'],key=lambda e:e['at'])
        self.closed, self.blocked = set(), set()
        self.due = {i:z.due for i,z in zones.items()}
        self.pending = set(zones)
        self.urgent = {}
        self.previous = []
        self.records, self.frames, self.curves = [],[],[]
        self.reason = ''
        self.rate = config['transfer_pct_per_m']
        self.speed = config['speed_mps']
        self.reserve = config['reserve_pct']
        self.factor = config['return_factor']

    def distance(self, a, b):
        return math.inf if (a,b) in self.blocked else self.roads[a,b]

    def required(self, i):
        return self.reserve + self.factor*self.rate*self.distance(i,HOME)

    def deadline(self, i):
        return min(self.due[i],self.urgent.get(i,math.inf))

    def priority(self, i):
        z = self.zones[i]
        slack = (self.deadline(i)-self.now-z.seconds)/z.period
        return z.weight*(1+3*max(0,min(2,1-slack))**2) + (60 if i in self.urgent else 0)

    def release(self):
        return [i for i,z in self.zones.items()
                if i not in self.pending and self.due[i]-z.lead <= self.now+1e-8]

    def extra_wakeups(self):
        return []

    def fit(self, pos, bat, i):
        z = self.zones[i]
        return (bat > self.c['low_pct'] and
                bat-self.rate*self.distance(pos,i)-z.energy >= self.required(i)-1e-8)

    def decode(self, order):
        # Only the first action is committed. Subsequent visits estimate the cost
        # of this permutation under the current state, without seeing future events.
        t, pos, bat = self.now,self.pos,self.bat
        todo, route = list(order),[]
        cost = used = 0.
        while todo:
            feasible = [i for i in todo if self.fit(pos,bat,i)]
            if not feasible:
                if pos == HOME and bat >= 100:
                    break
                if self.required(pos) > bat+1e-8 and pos != HOME:
                    break
                if not any(self.fit(HOME,100,i) for i in todo):
                    break
                leg = self.distance(pos,HOME)
                used += leg*self.rate
                t += leg/self.speed + self.c['charge_s']
                route.append(HOME)
                pos,bat = HOME,100.
                continue
            i = next((x for x in feasible if x in self.urgent),feasible[0])
            todo.remove(i)
            z = self.zones[i]
            leg = self.distance(pos,i)
            t += leg/self.speed + z.seconds
            energy = leg*self.rate+z.energy
            bat -= energy
            used += energy
            cost += self.tasks[i][1]*(0.12*(t-self.now)+3*max(0,t-self.deadline(i)))
            route.append(i)
            pos = i
        if pos != HOME and self.required(pos) <= bat+1e-8:
            leg = self.distance(pos,HOME)
            t += leg/self.speed
            used += leg*self.rate
            route.append(HOME)
        return (len(todo),t-self.now+6*used+cost),route

    def evaluate(self, order):
        return self.decode(order)[0]

    def plan(self):
        # Reuse OX, swap mutation, tournament selection and restart from scheduler.py.
        ids = [i for i in self.zones if i in self.pending and i not in self.closed
               and math.isfinite(self.distance(i,HOME))]
        self.tasks = {i:(self.zones[i].seconds,self.priority(i),0,self.deadline(i)) for i in ids}
        self.d = {(a,b):self.distance(self.pos if a==START else a,b)
                  for a in [START]+ids for b in ids}
        if self.pos != HOME and self.bat+1e-8 < self.required(self.pos):
            return [],[]
        order,h = solve(self,True,self.previous,trace=self.trace)
        route = self.decode(order)[1]
        if not route and self.pos == HOME and self.bat <= self.c['low_pct']:
            route = [HOME]
        return route,h

    @staticmethod
    def trace(score):
        return score[1] if not score[0] else None

    def change(self, e):
        k = e['kind']
        i = e.get('zone')
        if k == 'urgent':
            self.pending.add(i)
            self.urgent[i] = min(e['at']+e['within_s'],self.urgent.get(i,math.inf))
            return f'{i} 紧急巡检 · 限时 {e["within_s"]} s'
        if k in ('close','open'):
            (self.closed.add if k=='close' else self.closed.discard)(i)
            return i + (' 暂停进入' if k=='close' else ' 恢复开放')
        if k in ('block','unblock'):
            road = e['from'],e['to']
            (self.blocked.add if k=='block' else self.blocked.discard)(road)
            return ' → '.join(road) + (' 道路封闭' if k=='block' else ' 道路恢复')
        old = self.bat
        self.bat = float(e['pct'])
        return f'电量修正 {old:.1f}% → {self.bat:g}%'

    def snapshot(self, title, kind, before, route, at, old_bat):
        state = []
        for i,z in self.zones.items():
            if i not in self.pending:
                status = '等待周期'
            elif i in self.closed:
                status = '禁止进入'
            elif not math.isfinite(self.distance(i,HOME)):
                status = '无返程路'
            elif not math.isfinite(self.distance(self.pos,i)):
                status = '直达受阻'
            elif not self.fit(self.pos,self.bat,i):
                status = '电量受限'
            else:
                status = '可执行'
            state.append(dict(id=i,due=self.deadline(i),weight=self.priority(i),state=status,
                              urgent=i in self.urgent,pending=i in self.pending))
        self.frames.append(dict(title=title,kind=kind,at=at,time=self.now,pos=self.pos,
                                old=old_bat,bat=self.bat,before=before,after=route,
                                closed=sorted(self.closed),blocked=sorted(self.blocked),state=state))

    def record(self, action, target, seconds, meters, battery, **extra):
        self.records.append(dict(action=action,origin=self.pos,target=target,start=self.now,
                                 finish=self.now+seconds,meters=meters,old=self.bat,bat=battery,
                                 **extra))
        self.now += seconds
        self.pos,self.bat = target,battery

    def home(self):
        if self.bat+1e-8 < self.required(self.pos):
            self.reason = '暂停：返程道路或含冗余的返程电量不足'
            return
        leg = self.distance(self.pos,HOME)
        self.record('返航',HOME,leg/self.speed,leg,self.bat-leg*self.rate)

    def execute(self, i):
        if i == HOME:
            if self.pos != HOME:
                self.home()
            else:
                self.record('充电',HOME,self.c['charge_s'],0,100.)
            return
        z = self.zones[i]
        leg = self.distance(self.pos,i)
        check(self.fit(self.pos,self.bat,i) and i not in self.closed,'拒绝不可行任务')
        deadline = self.deadline(i)
        self.record('紧急' if i in self.urgent else '巡检', i, leg/self.speed+z.seconds,
                    leg+z.meters,self.bat-leg*self.rate-z.energy,
                    due=deadline,weight=self.priority(i),required=self.required(i),
                    transfer_m=leg,inside_m=z.meters,service_s=z.seconds)
        self.pending.remove(i)
        self.urgent.pop(i,None)
        self.due[i] = self.now + z.period

    def run(self):
        stop = self.c['duration_s']
        while not self.reason:
            # Events received during travel/coverage take effect at the next boundary.
            released = self.release()
            route,h = self.plan()
            if not self.frames:
                self.snapshot('初始巡检计划','start',[],route,0,self.bat)
            if self.now >= stop:
                self.pending.update(i for i in released if self.due[i]-self.zones[i].lead < stop)
            elif released:
                before = route
                self.pending.update(released)
                route,h = self.plan()
                self.snapshot('周期复检 · '+' / '.join(released),'period',before,route,
                              min(self.due[i]-self.zones[i].lead for i in released),self.bat)
            while self.events and self.events[0]['at'] <= self.now:
                e = self.events.pop(0)
                before,old = route,self.bat
                title = self.change(e)
                route,h = self.plan()
                self.snapshot(title,e['kind'],before,route,e['at'],old)
                if self.reason:
                    break
            if self.reason:
                break
            if self.pos != HOME and self.bat+1e-8 < self.required(self.pos):
                self.reason = '暂停：返程道路或含冗余的返程电量不足'
                break
            if self.now >= stop:
                if self.pos != HOME:
                    self.home()
                break
            if route:
                self.curves.extend(dict(time_s=self.now,generation=g,objective=v) for g,v in enumerate(h))
                self.previous = [i for i in route[1:] if i != HOME]
                self.execute(route[0])
            else:
                wake = min([stop]+self.extra_wakeups()+[e['at'] for e in self.events]+
                           [self.due[i]-z.lead for i,z in self.zones.items() if i not in self.pending])
                self.record('待命',HOME,wake-self.now,0,self.bat)
        return self



def export_csv(path, rows, fields):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=fields.split())
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--stress', action='store_true',help='使用密集周期测试集')
    mode.add_argument('--plant', action='store_true',help='仅运行原工厂的 A–D 区')
    args = parser.parse_args()
    sim = Dispatch(*load(args.stress,args.plant)).run()
    report = OUT / ('stress' if args.stress else 'plant' if args.plant else 'dynamic')
    write_report(sim,report,args.stress,args.plant)


def write_report(sim,report,stress=False,plant=False,**extras):
    report.mkdir(exist_ok=True,parents=True)
    data = dict(zones={i:asdict(z) for i,z in sim.zones.items()},frames=sim.frames,
                records=sim.records,config=sim.c,reason=sim.reason,pending=sorted(sim.pending),
                end=sim.now,remaining=sim.bat,location=sim.pos,stress=stress,plant=plant,**extras)
    template = (ROOT/'report_template.html').read_text(encoding='utf-8-sig')
    raw = json.dumps(data,ensure_ascii=False,allow_nan=False)
    (report/'report.html').write_text(template.replace('__SIMULATION__',raw.replace('<',r'\u003c')),encoding='utf8')
    export_csv(report/'execution.csv',sim.records,
               'action origin target start finish meters transfer_m inside_m service_s old bat required weight due')
    export_csv(report/'events.csv',[dict(event=f['title'],received=f['at'],decision=f['time'],
                position=f['pos'],before=' > '.join(f['before']),after=' > '.join(f['after']),
                battery=f['bat'],closed=' '.join(f['closed']),score=f.get('score')) for f in sim.frames],
               'event received decision position before after battery closed score')
    export_csv(report/'priorities.csv',[dict(frame=n,decision=f['time'],**s)
               for n,f in enumerate(sim.frames) for s in f['state']],
               'frame decision id state pending urgent weight due'+(' base' if 'jobs' in extras else ''))
    export_csv(report/'convergence.csv',sim.curves,'time_s generation objective')
    export_csv(report/'distances.csv',[{'from':i,**{j:sim.roads[i,j] for j in [HOME,*sim.zones]}}
               for i in [HOME,*sim.zones]],'from BASE '+' '.join(sim.zones))
    for f in sim.frames:
        if f['kind']!='period':
            print(f"{f['time']:7.1f}s  {f['title']}   {' > '.join(f['after']) or '无可执行序列'}")
    print(sim.reason or '仿真结束', sim.pos, f'{sim.bat:.1f}%', '已发布待办',sorted(sim.pending))
    print(report/'report.html')


if __name__ == '__main__':
    main()
