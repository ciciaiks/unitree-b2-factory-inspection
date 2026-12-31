"""Offline reference and auditable, per-component analysis of the ROS logs."""
import argparse
import csv
import json
from pathlib import Path
from collections import Counter
import numpy as np

from cycle_model import experiment, HOME
from mission import ROOT, MAP
from dynamic import load, Dispatch, write_report, export_csv

STUDY = ROOT/'docs/study'
CASES = ['scored', 'plant']


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)+'\n',
                    encoding='utf8', newline='\n')


def table(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]), delimiter='\t',lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def read(folder, name):
    with (folder/(name+'.jsonl')).open(encoding='utf8') as f:
        return [json.loads(row) for row in f]


def offline():
    # The original plant CSV uses illustrative Manhattan costs. Retain it
    # separately and change only the map / service calibration for pairing.
    grid = json.loads((MAP/'transfers.json').read_text())
    results = {}
    for case in ['plant_original', 'plant', 'scored']:
        output = STUDY/'windows'/case
        sim = (Dispatch(*load(plant=True)) if case=='plant_original' else experiment(case).ga).run()
        extra = {} if case=='plant_original' else dict(grid=grid,source=grid['map'])
        if case == 'scored':
            extra.update(jobs=sim.jobs,policy=sim.policy)
        write_report(sim,output,plant=True,**extra)
        if case == 'scored':
            export_csv(output/'tickets.csv',sim.jobs,
                       'id kind title zone score effective at received deadline mode status finish detour_m')
        stages = [dict(target=r['target'] if r['origin']!=HOME or r['target']!=HOME
                       else ('charge' if r['action']=='充电' else 'wait'),
                       start=r['start'],finish=r['finish'],meters=r['meters'],
                       old=r['old'],bat=r['bat'],due=r.get('due')) for r in sim.records]
        results[case] = dict(stages=stages, metrics=metrics(stages),
                             pending=sorted(sim.pending), jobs=getattr(sim,'jobs',[]),
                             events=sim.c['events'])
    write_json(STUDY/'windows/summary.json',results)
    return results


def metrics(stages):
    drives = [s for s in stages if s['target'] not in ('charge','wait')]
    visits = [s for s in drives if s['target']!=HOME]
    def seconds(kind):
        return sum(s['finish']-s['start'] for s in stages if s['target']==kind)
    return dict(sequence=[s['target'] for s in drives], visits=len(visits),
                by_area=dict(Counter(s['target'] for s in visits)),
                returns=len(drives)-len(visits),
                late=sum(s['finish'] > s['due']+1e-6 for s in visits),
                lateness_s=round(sum(max(0,s['finish']-s['due']) for s in visits),2),
                distance_m=round(sum(s['meters'] for s in drives),2),
                duration_s=round(stages[-1]['finish'],2),
                task_s=round(sum(s['finish']-s['start'] for s in drives),2),
                wait_s=round(seconds('wait'),2),charge_s=round(seconds('charge'),2),
                energy_pp=round(sum(s['old']-s['bat'] for s in drives),3),
                min_battery=round(min(s['bat'] for s in drives),3),
                final_battery=round(stages[-1]['bat'],3))


def gaps(m):
    # Exact signed distance to the rectangular body minus cart radius.
    c,s = np.cos(m[:,3]), np.sin(m[:,3])
    dx,dy = (m[:,4:6]-m[:,1:3]).T
    edge = np.column_stack((abs(dx*c+dy*s)-.56,abs(dy*c-dx*s)-.28))
    cart = np.linalg.norm(np.maximum(edge,0),axis=1)+np.minimum(edge.max(axis=1),0)-.32
    box = np.linalg.norm(m[:,6:8]-m[:,1:3],axis=1)-np.hypot(.56,.28)-np.hypot(.35,.35)
    return cart,box


def encounters(ex, m, epoch, require_complete=True):
    output = []
    cart,box = gaps(m)
    starts = [r for r in ex if r.get('crossing')=='wait' or 'bypass' in r]
    for start in starts:
        t = start['t']
        fixed = 'bypass' in start
        end = t if fixed else next((r['t'] for r in ex if r.get('crossing')=='release' and r['t']>t),None)
        if end is None:
            if require_complete:
                raise ValueError(f'No release after {t}')
            continue
        window = (m[:,0]>=t-1)&(m[:,0]<=end+(25 if fixed else 12))
        series = m[window]
        axis = series[0,6 if fixed else 4]
        sign = 1 if axis>series[0,1] else -1
        passed = sign*(series[:,1]-axis) >= 1.0
        dwell = series[(series[:,0] >= t+.3)&(series[:,0] < end)]
        output.append(dict(kind='box' if fixed else 'cart',start_s=round(t-epoch,3),
                    release_s=round(end-epoch,3),waiting_s=round(end-t,3),
                    min_gap_m=round((box if fixed else cart)[window].min(),4),
                    stopped_samples=int((abs(dwell[:,10])<.001).sum()),
                    dwell_samples=len(dwell),crossed=bool(passed.any()),
                    max_offset_m=round(abs(series[:,2]).max(),3) if fixed else None,
                    start_offset_x_m=round(start['pose'][0]-axis,3)))
    return output


def coverage(ex):
    rows = []
    for r in ex:
        if 'frames' not in r or r['area']==HOME:
            continue
        i = r['area']
        hits = [v for k,v in r['stations'].items() if k.startswith(i)]
        rows.append(dict(seq=r['seq'],area=i,frames=r['frames'],
             ground=r['acid'][0] if i=='A' else None,
             lower=r['acid'][1] if i=='A' else None,upper=r['acid'][2] if i=='A' else None,
             M01=r['readings'][0] if i=='B' else None,M02=r['readings'][1] if i=='B' else None,
             stations=sum(hits) if hits else None, expected=len(hits) if hits else None,
             oxygen=r['oxygen'] if i=='C' else None,pipe=r['pipe'] if i=='D' else None))
    return rows


def process(folder, require_complete=True, write=True):
    data = read(folder,'schedule')
    ex = read(folder,'execution')
    m = np.loadtxt(folder/'motion.tsv',skiprows=1)
    epoch = data[0]['t']
    case = data[0]['case']
    model = experiment(case)
    expected = model.ga.events
    observed = [r['received'] for r in data if 'received' in r]
    applied = [r['applied'] for r in data if 'applied' in r]
    if require_complete and (not data[-1].get('done') or data[-1]['pos']!=HOME
                             or observed != expected or applied != expected):
        raise ValueError(f'Run incomplete or unmatched event stream: {case}')
    stages, changes = [], []
    pending = rest = None
    archives = {r['seq']:r['archive'] for r in ex if 'archive' in r}
    accepted = {r['accepted']['seq']:r['accepted'] for r in ex if 'accepted' in r}
    battery = data[0]['battery']
    cumulative = 0.
    for row in data[1:]:
        t = round(row['t']-epoch,4)
        if 'seq' in row:
            pending = row
        if 'applied' in row or 'release' in row:
            event = row.get('applied',{})
            changes.append(dict(t=t,signal=event.get('at'),kind=event.get('kind','period'),
                           title=row.get('title','周期复检 '+' / '.join(row.get('release',[]))),
                           latency=round(t-event['at'],3) if event else None,
                           before=row['before'], after=row['after'], battery=row.get('battery',battery)))
        if 'rest' in row:
            rest = row
        if 'resume' in row:
            start = round(rest['t']-epoch,4)
            stages.append(dict(seq=None, origin=HOME, target=row['resume'],start=start,finish=t,
                      seconds=round(t-start,3),meters=0.,cumulative=round(cumulative,3),
                      old=battery,bat=row['battery'],due=None,required=None,dock_error=None))
            rest = None
        if 'result' in row:
            ack = row['result']
            key = ack['seq']
            area = ack['area']
            if (not ack['success'] or key != pending['seq'] or area!=pending['order'][0]
                    or accepted[key]['area'] != area or (area==HOME and not ack['docked'])):
                raise ValueError(f'Mismatched feedback {key}')
            start = round(pending['t']-epoch,4)
            finish = round(ack['t']-epoch,4)
            cumulative += ack['meters']
            error = np.linalg.norm(np.array(ack['pose'][:2])-model.ga.c['base']) if area==HOME else None
            stages.append(dict(seq=key,origin=pending['origin'],target=area,start=start,
                finish=finish,seconds=round(finish-start,3),meters=ack['meters'],
                cumulative=round(cumulative,3),old=pending['battery'],bat=row['battery'],
                due=pending['deadline'],required=pending['required'],dock_error=error))
            pending = None
        battery = row.get('battery',battery)
    counts = metrics(stages)
    observations = coverage(ex)
    if require_complete and (pending or rest or len(observations)!=counts['visits']):
        raise ValueError('Unpaired visit evidence')
    for visit in observations:
        visit['archive'] = archives[visit['seq']]
        visit['photos'] = len(list((folder/visit['archive']).glob('*.png')))
    audit = encounters(ex,m,epoch,require_complete)
    cart,box = gaps(m)
    delta = np.diff(m[:,0])
    guards = (folder/'guard.txt').read_text(encoding='utf8').splitlines()
    metrics_extra = dict(samples=len(m),largest_gap_s=round(delta.max(),3),
        stale_changes=sum('数据过期' in r for r in guards),
        cart_min_m=round(cart.min(),4),box_min_m=round(box.min(),4),
        min_margin_pp=round(min(s['bat']-s['required'] for s in stages if s['seq']),3),
        gate_wait_s=round(sum(v['waiting_s'] for v in audit),3),
        max_dock_error_m=round(max((r['dock_error'] for r in stages if r['target']==HOME),default=0),4),
        boundary_overhead_s=round(counts['duration_s']-counts['task_s']-counts['wait_s']-counts['charge_s'],2))
    initial = next(r['order'] for r in data if 'order' in r)
    summary = dict(case=case,epoch=epoch,initial=initial,metrics=counts,checks=metrics_extra,stages=stages,
            changes=changes,observations=observations,encounters=audit,
            jobs=data[-1].get('jobs',[]),pending=data[-1].get('pending',[]))
    if not write:
        return summary
    write_json(folder/'summary.json',summary)
    for k in ['stages','observations','encounters','changes']:
        if summary[k]:
            table(folder/(k+'.tsv'),summary[k])
    return summary


def compare():
    ref = json.loads((STUDY/'windows/summary.json').read_text(encoding='utf8'))
    rows = []
    for name in CASES:
        case = process(STUDY/name)
        for source, result in [('Windows',ref[name]),('Gazebo',case)]:
            m = result['metrics']
            rows.append(dict(case=name,source=source,**{k:v for k,v in m.items()
                            if k not in ('sequence','by_area')},route=' > '.join(m['sequence'])))
        print(name, case['metrics'],case['checks'])
    table(STUDY/'comparison.tsv', rows)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run',type=Path,help='Analyze a single completed ROS run')
    parser.add_argument('--windows',action='store_true',help='Rebuild the Windows references only')
    args = parser.parse_args()
    if args.run:
        print(process(args.run)['metrics'])
    else:
        offline()
        if not args.windows:
            compare()
