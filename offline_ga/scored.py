"""Area GA with event-level urgency and bounded insertion of optional visits."""
import argparse
import csv
import json
import math
from dataclasses import replace
from pathlib import Path

from dynamic import Dispatch, load, write_report, export_csv
from scheduler import HOME, ROOT, OUT, check, number


def read_policy(path=None):
    p = json.loads((path or ROOT/'event_policy.json').read_text(encoding='utf-8-sig'))
    check(0 < p['regular_min'] < p['urgent_min'] <= 100, '检查分级阈值')
    check(p['max_wait_s'] > 0 and min(p['max_detour_m'], p['max_extra_s'],
          p['deadline_guard_s']) >= 0, '检查顺路参数')
    for value in [*p['constraints'].values(),*(rule['score'] for rule in p['rules'].values())]:
        check(type(value) is int and 0<=value<=100, '事件分数须为 0–100 的整数')
    return p


def load_roads(path, zones):
    ids = {HOME,*zones}
    result = {}
    with Path(path).open(encoding='utf-8-sig',newline='') as f:
        for row in csv.DictReader(f):
            a,b = row['from'],row['to']
            key = a,b
            m = math.inf if row['distance_m']=='X' else number(row['distance_m'])
            check(a in ids and b in ids and key not in result and m>=0, '检查地图转场矩阵')
            result[key] = m
    check(len(result)==len(ids)**2 and result[HOME,HOME]==0, '地图转场矩阵缺失，禁止直线补值')
    return result


class ScoredDispatch(Dispatch):
    def __init__(self, config, zones, roads, policy):
        self.policy = policy
        super().__init__(dict(config,events=policy['events']),zones,roads)
        self.jobs = []
        self.current = None
        self.insertions = {}
        for e in self.events:
            k = e['kind']
            check(isinstance(k,str) and k and 0 <= e['at'] < config['duration_s'], '事件名称或时间无效')
            if k in ('close','open'):
                check(e['zone'] in zones,'未知禁入区')
            elif k in ('block','unblock'):
                check((e['from'],e['to']) in roads and e['from'] != e['to'],'道路无效')
            elif k == 'battery':
                check(0<=e['pct']<=100,'电量无效')
            else:
                rule = policy['rules'].get(k,{})
                if rule.get('mode')!='stop' and (e.get('score') is not None or 'score' in rule):
                    check(e.get('zone') in zones,'复核任务需指定有效厂区')
                value = e.get('score',rule.get('score'))
                check(value is None or (type(value) is int and 0<=value<=100),'事件分数应在0至100之间')
                check(e.get('within_s',1)>0,'事件时限应为正数')

    def outstanding(self, i=None):
        return [j for j in self.jobs if j['status']=='待处理' and (i is None or j['zone']==i)]

    def change(self,e):
        k = e['kind']
        if k in ('close','open','block','unblock','battery'):
            self.current = dict(kind=k,score=self.policy['constraints'][k],status='状态更新')
            return super().change(e)
        rule = self.policy['rules'].get(k,{})
        score = e.get('score',rule.get('score'))
        title = rule.get('label',k)
        zone = e.get('zone','')
        self.current = job = dict(id=len(self.jobs)+1,kind=k,title=title,zone=zone,
            score=score,at=e['at'],received=self.now,deadline=e['at']+e['within_s']
            if 'within_s' in e else None,status='待处理',mode='',finish=None,detour_m=None)
        self.jobs.append(job)
        if rule.get('mode')=='stop':
            self.reason = '暂停：'+title
            job.update(status='停机',score=100)
        elif score is None:
            job.update(status='待人工分级',mode='不自动派工')
        return (zone+' '+title).strip()

    def update_queue(self):
        self.urgent.clear()
        for job in self.outstanding():
            i = job['zone']
            z = self.zones[i]
            score = job.get('effective',job['score'])
            wait = self.now - job['at']
            if wait >= self.policy['max_wait_s']:
                score = max(score,self.policy['regular_min'])
            if job['deadline'] is not None:
                # Use a finite estimate even if the direct road is closed.
                leg = self.distance(self.pos,i)
                if not math.isfinite(leg):
                    leg = self.distance(HOME,i)
                if job['deadline']-self.now <= z.seconds+leg/self.speed+self.policy['deadline_guard_s']:
                    score = max(score,self.policy['urgent_min'])
            job['effective'] = score
            if score >= self.policy['regular_min']:
                self.pending.add(i)
            if score >= self.policy['urgent_min']:
                self.urgent[i] = min(self.urgent.get(i,math.inf),job['deadline'] or math.inf)
        self.scores = {i:max((j['effective'] for j in self.outstanding(i)),default=0)
                       for i in self.zones}

    def priority(self,i):
        return self.scores[i]

    def deadline(self,i):
        return min([self.due[i]]+[j['deadline'] for j in self.outstanding(i) if j['deadline'] is not None])

    def extra_wakeups(self):
        times = []
        for j in self.outstanding():
            times.append(j['at']+self.policy['max_wait_s'])
            if j['deadline'] is not None:
                i = j['zone']
                times.append(j['deadline']-self.zones[i].seconds-self.distance(HOME,i)/self.speed
                             -self.policy['deadline_guard_s'])
        return [t for t in times if t>self.now+1e-6]

    def decode(self, order):
        # Pairwise precedence is strict for feasible emergency visits. Regular
        # event response breaks ties after number and duration of late visits.
        t,pos,bat = self.now,self.pos,self.bat
        route,todo = [],list(order)
        distance = late_seconds = response = 0.
        late_count = 0
        while todo:
            ready = [i for i in todo if self.fit(pos,bat,i)]
            need_charge = any(i in self.urgent and i not in ready and
                              self.fit(HOME,100,i) and math.isfinite(self.distance(pos,i))
                              for i in todo)
            if not ready or (need_charge and not any(i in self.urgent for i in ready)):
                if (pos==HOME and bat>=100) or not any(self.fit(HOME,100,i) for i in todo):
                    break
                if pos!=HOME and self.required(pos)>bat+1e-8:
                    break
                leg = self.distance(pos,HOME)
                distance += leg
                t += leg/self.speed+self.c['charge_s']
                route.append(HOME)
                pos,bat = HOME,100.
                continue
            emergencies = [i for i in ready if i in self.urgent]
            if emergencies:
                i = min(emergencies,key=lambda a:(-self.scores[a],self.deadlines[a]))
            else:
                i = ready[0]
            todo.remove(i)
            z = self.zones[i]
            leg = self.distance(pos,i)
            distance += leg+z.meters
            t += leg/self.speed+z.seconds
            bat -= self.rate*leg+z.energy
            late = max(0,t-self.deadlines[i])
            late_seconds += late
            late_count += int(late>1e-7)
            if self.scores[i]>=self.policy['regular_min']:
                response += self.scores[i]*(t-self.now)
            route.append(i)
            pos = i
        if pos != HOME and self.required(pos)<=bat+1e-8:
            distance += self.distance(pos,HOME)
            route.append(HOME)
        return (len(todo),late_count,late_seconds,response,distance),route

    @staticmethod
    def trace(score):
        return score[-1] if not score[0] else None

    def simulate(self, route):
        t,bat,pos = self.now,self.bat,self.pos
        finishes = {}
        for index,i in enumerate(route):
            leg = self.distance(pos,i)
            if not math.isfinite(leg):
                return None
            t += leg/self.speed
            if i==HOME:
                if pos!=HOME and self.required(pos)>bat+1e-8:
                    return None
                if index<len(route)-1:
                    bat = 100.
                    t += self.c['charge_s']
            else:
                if i in self.closed or not self.fit(pos,bat,i):
                    return None
                t += self.zones[i].seconds
                bat -= leg*self.rate+self.zones[i].energy
                finishes[i] = t
            pos = i
        return finishes

    def insert(self, route, i):
        # Do not create a dedicated outing, interrupt a high-priority visit,
        # add a charging stop, or increase lateness on any existing commitment.
        original = self.simulate(route)
        if original is None or i in self.closed:
            return None
        candidates = []
        for k,b in enumerate(route):
            if any(x in self.urgent for x in route[k:]):
                continue
            a = self.pos if k==0 else route[k-1]
            if a==b==HOME:
                continue
            extra = self.distance(a,i)+self.distance(i,b)-self.distance(a,b)
            seconds = extra/self.speed+self.zones[i].seconds
            if extra>self.policy['max_detour_m'] or seconds>self.policy['max_extra_s']:
                continue
            trial = route[:k]+[i]+route[k:]
            times = self.simulate(trial)
            if times is None or times[i] > min(self.deadlines[i],self.c['duration_s']):
                continue
            if any(times[x] > max(when,self.deadlines[x])+1e-7 for x,when in original.items()):
                continue
            candidates.append((extra,k,trial))
        return min(candidates) if candidates else None

    def plan(self):
        self.update_queue()
        self.deadlines = {i:self.deadline(i) for i in self.zones}
        self.insertions = {}
        if self.reason:
            return [],[]
        route,h = super().plan()
        low = sorted({j['zone'] for j in self.outstanding()}-self.pending,
                     key=lambda i:(-self.scores[i],self.deadlines[i],i))
        for i in low:
            result = self.insert(route,i)
            if result:
                extra,_,route = result
                self.insertions[i] = round(extra,2)
        for j in self.outstanding():
            i = j['zone']
            if i in self.closed:
                mode = '禁入暂缓'
            elif i not in route:
                mode = '等待顺路' if i not in self.pending else '受限暂缓'
            elif i in self.insertions:
                mode = '顺路插入'
            elif j['effective']>=self.policy['urgent_min']:
                mode = '优先处置'
            elif j['effective']>j['score']:
                mode = '等待升级'
            elif j['effective']>=self.policy['regular_min']:
                mode = '正常排程'
            else:
                mode = '同区合并'
            j.update(mode=mode,detour_m=self.insertions.get(i,0 if mode=='同区合并' else None))
        return route,h

    def snapshot(self,title,kind,before,route,at,old_bat):
        super().snapshot(title,kind,before,route,at,old_bat)
        f = self.frames[-1]
        f['jobs'] = [j.copy() for j in self.jobs if j['finish'] is None]
        f['score'] = None if kind in ('start','period') else self.current.get('score')
        for row in f['state']:
            row['base'] = max((j['score'] for j in self.outstanding(row['id'])),default=None)
            if row['id'] in self.insertions:
                row.update(state='顺路插入',pending=True)

    def execute(self,i):
        jobs = self.outstanding(i)
        if i in self.insertions:
            self.pending.add(i)
        super().execute(i)
        for j in jobs:
            j['finish'] = self.now
            j['status'] = '超时完成' if j['deadline'] and self.now>j['deadline'] else '完成'
        if jobs:
            self.records[-1]['action'] = '、'.join(sorted({j['mode'] for j in jobs}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--roads',type=Path,help='完整的四厂区有向距离 CSV')
    parser.add_argument('--policy',type=Path,help='自定义事件规则和序列 JSON')
    args = parser.parse_args()
    c,z,r = load(plant=True)
    grid = None
    source = '示例距离矩阵'
    if args.roads:
        r = load_roads(args.roads,z)
        source = args.roads.name
        layout = args.roads.with_suffix('.json')
        if layout.exists():
            grid = json.loads(layout.read_text(encoding='utf8'))
            check(grid['candidate'] and grid['grid_candidate'],'固定路线尚未通过地图检查')
            for (a,b),m in r.items():
                points = grid['paths'].get(a+'-'+b)
                if not points:
                    check(math.isinf(m),'地图缺少转场路线')
                else:
                    length = sum(math.dist(x,y) for x,y in zip(points,points[1:]))
                    check(abs(m-length)<.01,'转场长度和地图不匹配')
            source = grid['map']
            if not grid['fixed_route']:
                source += ' · 候选路线（区内成本估算）'
                for i,delta in grid['delta_m'].items():
                    b = z[i]
                    factor = (b.meters+delta)/b.meters
                    z[i] = replace(b,meters=b.meters+delta,seconds=b.seconds*factor,energy=b.energy*factor)
    policy = read_policy(args.policy)
    sim = ScoredDispatch(c,z,r,policy).run()
    report = OUT/('scored_map' if args.roads else 'scored')
    write_report(sim,report,plant=True,jobs=sim.jobs,policy=sim.policy,
                 source=source,grid=grid)
    export_csv(report/'tickets.csv',sim.jobs,
               'id kind title zone score effective at received deadline mode status finish detour_m')
    for j in sim.jobs:
        print(j['title'],j['zone'],j['score'],j['mode'],j['status'],j['detour_m'])


if __name__=='__main__':
    main()
