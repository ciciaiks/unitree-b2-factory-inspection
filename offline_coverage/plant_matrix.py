"""Turn an aligned FAST-LIO occupancy grid into directed transfers for scored.py."""
import argparse
import base64
import csv
import io
import json
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree
import yaml

from check_prior import check, DOCK, reference

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'offline_ga'))
from dynamic import load, HOME


def adjust_arcs(steps, mask, to_map, origin, rot, res, free, radius):
    """Preserve target order, reconnect failed A segments on a local clearance grid."""
    tree = cKDTree(origin+(np.column_stack(np.where(~free))[:,::-1]+.5)*res)
    def index(xy):
        return np.floor((to_map(xy)-origin)/res).astype(int)

    def point(xy):
        return ((np.array(xy)+.5)*res+origin-to_map([0.,0.]))@rot.T

    def visible(a,b):
        n = 2+math.ceil(np.linalg.norm(a-b)/.005)
        x,y = index(np.linspace(a,b,n)).T
        return mask[y,x].all() and tree.query(to_map(np.linspace(a,b,n)))[0].min() > radius+.003

    _,near = distance_transform_edt(~mask,return_indices=True)
    output = []
    for step in steps:
        goal = np.array(step[:2])
        if step[5]!='A':
            output.append(step)
            continue
        x,y = index(goal)
        if not mask[y,x] or tree.query(to_map(goal))[0] <= radius+.003:
            if step[2]<=0:
                raise ValueError('A entrance or exit not verified')
            fixed = point(near[:,y,x][::-1])
            if np.linalg.norm(fixed-goal)>1.1:
                raise ValueError('Candidate too far from target')
            goal = fixed
        start = np.array(output[-1][:2])
        if not visible(start,goal):
            # Allow a local detour; the full reference route remains separate.
            ends = index([start,goal])
            pad = math.ceil(11/res)
            lo = np.maximum(0,ends.min(axis=0)-pad)
            hi = ends.max(axis=0)+pad+1
            local = mask[lo[1]:hi[1],lo[0]:hi[0]]
            w = local.shape[1]
            src,dst = (ends-lo) @ [1,w]
            costs,prev = dijkstra(graph(local),directed=False,indices=src,return_predecessors=True)
            if not np.isfinite(costs[dst]):
                raise ValueError(f'No local route between {start} and {goal}')
            walk = [dst]
            while walk[-1]!=src:
                walk.append(int(prev[walk[-1]]))
            candidates = [point(lo+[i%w,i//w]) for i in reversed(walk)]+[goal]
            while candidates:
                j = next(i for i in reversed(range(len(candidates))) if visible(start,candidates[i]))
                start = candidates[j]
                candidates = candidates[j+1:]
                if candidates:
                    output.append((*start,*step[2:]))
        output.append((*goal,*step[2:]))
    return output


def lengths(steps):
    amounts = {i:0. for i in 'ABCD'}
    prev = np.array(DOCK[:2])
    for step in steps:
        phase = step[5].replace('exit ','').split('-')[0]
        if phase in amounts:
            amounts[phase] += np.linalg.norm(prev-step[:2])
        prev = np.array(step[:2])
    return amounts


def trajectory_clearance(steps, to_map, origin, res, free):
    """Evaluate the polyline itself against the original non-free cell centres.

    The distance function is 1-Lipschitz. Subtract half the sample spacing for
    a lower bound between samples. No obstacle or unknown cell is removed.
    """
    blocked = np.column_stack(np.where(~free))[:,::-1]
    tree = cKDTree(origin+(blocked+.5)*res)
    samples = []
    last = np.array(DOCK[:2])
    for step in steps:
        target = np.array(step[:2])
        n = 1+math.ceil(np.linalg.norm(last-target)/.002)
        samples.append(np.linspace(last,target,n))
        last = target
    pts = to_map(np.vstack(samples))
    boundary = np.minimum(pts-origin,origin+res*np.array(free.shape[::-1])-pts).min()
    return float(min(tree.query(pts)[0].min()-.001,boundary-.001))


def graph(mask):
    """8-connected graph, both adjacent cardinal cells required for diagonals."""
    h,w = mask.shape
    a,b,c = [],[],[]
    for dy,dx in ((0,1),(1,0),(1,1),(1,-1)):
        y,x = np.nonzero(mask)
        ok = (x+dx>=0)&(x+dx<w)&(y+dy<h)
        y,x = y[ok],x[ok]
        ok = mask[y+dy,x+dx]&mask[y,x+dx]&mask[y+dy,x]
        src = y[ok]*w+x[ok]
        a.append(src)
        b.append(src+dy*w+dx)
        c.append(np.full(len(src),math.hypot(dx,dy)))
    return csr_matrix((np.concatenate(c),(np.concatenate(a),np.concatenate(b))),shape=(h*w,h*w))


def extract(path, transform, radius, output):
    meta = yaml.safe_load(path.read_text(encoding='utf8'))
    res = meta['resolution']
    ox,oy,yaw = meta['origin']
    if meta.get('mode','trinary')!='trinary' or meta['negate'] or yaw!=0:
        raise ValueError('Only an unrotated trinary FAST-LIO PGM is supported')
    with Image.open(path.parent/meta['image']) as im:
        raw = np.flipud(np.array(im.convert('L')))
    free = (1-raw/255.)<meta['free_thresh']
    clearance = distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*res
    mask = clearance>radius
    grid = graph(mask)
    h,w = mask.shape
    dx,dy,angle = transform
    rot = np.array([[math.cos(angle),math.sin(angle)],[-math.sin(angle),math.cos(angle)]])
    def to_map(pts):
        return np.array(pts)@rot + [dx,dy]

    def index(coords):
        x,y = np.floor((to_map(coords)-[ox,oy])/res).astype(int)
        if not (0<=x<w and 0<=y<h and mask[y,x]):
            raise ValueError(f'Endpoint outside connected free space: {coords}')
        return int(y*w+x)

    def center(idx):
        return np.array([ox+(idx%w+.5)*res,oy+(idx//w+.5)*res])

    c,zones,_ = load(plant=True)
    entries = {HOME:c['base'],**{i:z.entry for i,z in zones.items()}}
    exits = {HOME:c['base'],**{i:z.exit for i,z in zones.items()}}
    if tuple(c['base'])!=DOCK[:2]:
        raise ValueError('Dock mismatch')
    roads = []
    paths = {}
    for a,source in exits.items():
        start = index(source)
        costs,prev = dijkstra(grid,directed=False,indices=start,return_predecessors=True)
        for b,target in entries.items():
            goal = index(target)
            if not np.isfinite(costs[goal]):
                roads.append((a,b,'X'))
                continue
            walk = [goal]
            while walk[-1]!=start:
                walk.append(int(prev[walk[-1]]))
            points = np.vstack([to_map(source),*(center(k) for k in reversed(walk)),to_map(target)])
            if start==goal:
                points = points[[0,-1]]
            distance = np.linalg.norm(np.diff(points,axis=0),axis=1).sum()
            roads.append((a,b,round(float(distance),4)))
            paths[a+'-'+b] = points.round(4).tolist()
    output.mkdir(parents=True,exist_ok=True)
    with (output/'transfers.csv').open('w',encoding='utf-8-sig',newline='') as f:
        out = csv.writer(f)
        out.writerow(['from','to','distance_m'])
        out.writerows(roads)
    buffer = io.BytesIO()
    Image.fromarray(np.flipud(raw)).save(buffer,format='PNG')
    result = dict(map=path.name,world_to_map=list(transform),radius=radius,
                  width=w,height=h,origin=[ox,oy],res=res,
                  png=base64.b64encode(buffer.getvalue()).decode('ascii'),
                  all_transfers=all(d!='X' for _,_,d in roads),
                  fixed_route=check(path,transform,radius),
                  south_b=check(path,transform,radius,True),paths=paths)
    candidate = list(reference(not result['fixed_route']))
    if not result['fixed_route'] and not result['south_b']:
        regions, _ = label(mask)
        connected = regions == regions.ravel()[index(DOCK[:2])]
        candidate = adjust_arcs(candidate,connected,to_map,np.array([ox,oy]),rot,res,free,radius)
    result['grid_candidate'] = check(path,transform,radius,steps=candidate)
    result['continuous_min_m'] = trajectory_clearance(candidate,to_map,np.array([ox,oy]),res,free)
    result['candidate'] = result['grid_candidate'] and result['continuous_min_m'] > radius
    print('Candidate vs original obstacle centres, lower bound:',result['continuous_min_m'])
    if not result['candidate']:
        raise ValueError('No validated candidate. Do not dispatch.')
    (output/'candidate.json').write_text(json.dumps(candidate,default=lambda v:v.item()),encoding='utf8')
    segments = {i: [list(to_map(z.entry))] for i,z in zones.items()}
    old,new = lengths(reference()), lengths(candidate)
    for step in candidate:
        phase = step[5].replace('exit ','').split('-')[0]
        if phase in segments:
            segments[phase].append(list(to_map(step[:2]).round(4)))
    result['delta_m'] = {i:new[i]-old[i] for i in old}
    result['segments'] = segments
    result['labels'] = {i:list(to_map(v)) for i,v in {HOME:c['base'],**c['map_centers']}.items()}
    (output/'transfers.json').write_text(json.dumps(result,ensure_ascii=False),encoding='utf8')
    print('All directed pairs connected:',result['all_transfers'])
    print('Reference route:',result['fixed_route'])
    return result,to_map,raw,clearance,meta


def plot(path, output, data):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    result,to_map,raw,clearance,meta = data
    r = meta['resolution']
    x,y,_ = meta['origin']
    extent = (x,x+r*raw.shape[1],y,y+r*raw.shape[0])
    grid = np.where(raw<90,0,np.where(raw<230,1,2))
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','Noto Sans CJK JP','DejaVu Sans'],'axes.unicode_minus':False})
    fig,ax = plt.subplots(figsize=(11,8.5),constrained_layout=True)
    ax.imshow(grid,origin='lower',extent=extent,interpolation='nearest',
              cmap=ListedColormap(['#213544','#c5cdd3','#fafbfc']))
    alternative = not result['fixed_route']
    candidate = json.loads((output/'candidate.json').read_text(encoding='utf8'))
    pts = to_map([DOCK[:2]]+[p[:2] for p in candidate])
    ax.plot(*pts.T,lw=1.5,color='#0a867d',label='修正后候选路线' if alternative else '原固定覆盖参考路线')
    if alternative:
        original = to_map([[16.5,9.85],[16.5,12.5],[25.3,12.5],[25.3,9.85]])
        ax.plot(*original.T,'--',lw=1.7,color='#b73c41',label='原 B 区北通道')
    tour = path.parent/'tour.log'
    if tour.exists():
        readings = []
        for line in tour.read_text(encoding='utf-8').splitlines():
            parts = line.split()
            if len(parts)>=7 and parts[1].isdigit():
                readings.append([float(v) for v in parts[-2:]])
        if readings:
            ax.scatter(*np.array(readings).T,c='#ed8330',s=5,label='到达航点时的 FAST-LIO 位置',zorder=4)
    ax.scatter(*pts[0],marker='s',s=70,color='#254dae',label='充电桩',zorder=5)
    for i,xy in load(plant=True)[0]['map_centers'].items():
        ax.text(*to_map(xy),i,ha='center',va='center',fontsize=12,color='white',
                bbox=dict(facecolor='#183752',pad=4,edgecolor='none'))
    ax.set(xlabel='x (m)',ylabel='y (m)')
    ax.set_title('B2   /   全厂先验栅格与巡检参考路线     ·     '+path.name,loc='left',fontsize=15,pad=12)
    ax.legend(loc='lower center',bbox_to_anchor=(.5,-.15),ncol=3,frameon=False)
    fig.savefig(output/'prior.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('yaml',type=Path)
    cli.add_argument('--world-to-map',nargs=3,type=float,required=True)
    cli.add_argument('--output',type=Path)
    args=cli.parse_args()
    directory = args.output or args.yaml.parent
    data = extract(args.yaml,args.world_to_map,.80,directory)
    plot(args.yaml,directory,data)
