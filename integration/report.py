"""Compute mission results from original ROS logs. Run on Linux or Windows."""
import argparse
import json
from pathlib import Path
import re
import numpy as np
from PIL import Image
import yaml

from mission import MAP


def read(directory, name):
    with (directory/(name+'.jsonl')).open(encoding='utf8') as f:
        return [json.loads(row) for row in f]


def summarize(directory):
    schedule = read(directory, 'schedule')
    final = read(directory, 'patrol')[-1]
    steps = read(directory, 'execution')
    motion = np.loadtxt(directory/'motion.tsv', skiprows=1)
    poses = motion[:, 1:3]
    # Circumscribed discs give lower bounds at sampled instants, independent of yaw.
    dog = np.hypot(.56, .28)
    cart = np.linalg.norm(poses-motion[:, 4:6], axis=1)-dog-.32
    box = np.linalg.norm(poses-motion[:, 6:8], axis=1)-dog-np.hypot(.35, .35)
    c, s = np.cos(motion[:, 3]), np.sin(motion[:, 3])
    dx, dy = (motion[:, 4:6]-poses).T
    edge = np.column_stack([abs(dx*c+dy*s)-.56, abs(dy*c-dx*s)-.28])
    rect_gap = np.linalg.norm(np.maximum(edge, 0), axis=1)+np.minimum(edge.max(axis=1), 0)-.32
    calls = [r for r in schedule if 'order' in r]
    feedback = [r for r in schedule if 'result' in r]
    if not feedback or len(feedback) != len(calls) or 'pending' not in schedule[-1]:
        raise ValueError('Run incomplete, inspect schedule and joint.log')
    start = schedule[0]['t']
    stages = []
    for cmd, ack in zip(calls, feedback):
        result = ack['result']
        if result['area'] != cmd['order'][0] or cmd['seq'] != result['seq']:
            raise ValueError('Unexpected acknowledgement')
        stages.append(dict(area=result['area'], start_s=round(cmd['t']-start, 2),
                           end_s=round(ack['t']-start, 2), meters=round(result['meters'], 2),
                           estimated_battery_pct=round(ack['battery'], 2)))
    changes = []
    log = directory/'guard.txt'
    for line in log.read_text(encoding='utf-8').splitlines():
        m = re.search(r't=([0-9.]+) (\S+)', line)
        if m and start <= float(m[1]) <= schedule[-1]['t']:
            changes.append((float(m[1]), m[2]))
    yields = []
    for (t, reason), (end, _) in zip(changes, changes[1:]+[(schedule[-1]['t'], '')]):
        if reason != '横穿让行':
            continue
        mask = (motion[:, 0] >= t) & (motion[:, 0] < end)
        if mask.any():
            yields.append(dict(t=t, duration=round(end-t, 2), min_cart_gap=round(cart[mask].min(), 3),
                        stopped_samples=int(np.sum((motion[mask, 8] > .1) & (motion[mask, 10] == 0)))))
    photos = read(directory, 'images')
    if not all((directory/(p['subject']+'.png')).is_file() for p in photos):
        raise ValueError('Missing inspection image')
    summary = dict(epoch=start, initial=calls[0]['order'], stages=stages, jobs=feedback[-1]['jobs'],
                   pending=schedule[-1]['pending'], images=len(photos), final=final,
                   samples=len(motion), max_sample_interval=round(np.diff(motion[:, 0]).max(), 3),
                   min_box_gap_m=round(box.min(), 3), min_cart_gap_m=round(cart.min(), 3),
                   min_cart_rect_gap_m=round(rect_gap.min(), 3),
                   closest_cart_t=float(motion[rect_gap.argmin(), 0]),
                   crossing=[r for r in steps if 'crossing' in r],
                   bypass=[r['t'] for r in steps if 'bypass' in r], yields=yields)
    if (directory/'samples.npz').exists():
        with np.load(directory/'samples.npz') as samples:
            summary['missed_road_xy'] = samples['road_xy'][~samples['road']].round(3).tolist()
            # Post-run audit only. The road camera does not model the new crate.
            covered_by_box = (abs(samples['road_xy'][:, :2]-motion[0, 6:8]) <= .35).all(axis=1)
            recheck = covered_by_box | ~samples['road']
            summary['road_recheck_xy'] = samples['road_xy'][recheck, :2].round(3).tolist()
            summary['road_outside_box_seen'] = int((~recheck).sum())
            summary['covered_total'] = {k:[int(samples[k].sum()), int(samples[k].size)]
                                        for k in ['road', 'acid', 'pipe', 'oxygen']}
    (directory/'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False)+'\n',
                                          encoding='utf8', newline='\n')
    return summary, motion


def plot(directory, data, motion):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    meta = yaml.safe_load((MAP/'coverage_plant_lio.yaml').read_text())
    raster = np.asarray(Image.open(MAP/meta['image']))[::-1]
    x, y = meta['origin'][:2]
    h, w = np.array(raster.shape)*meta['resolution']
    fig = plt.figure(figsize=(13, 7.6), facecolor='#f6f8fa')
    grid = fig.add_gridspec(2, 2, width_ratios=(1.8, 1), hspace=.47, wspace=.18,
                            left=.055, right=.97, top=.81, bottom=.105)
    ax = fig.add_subplot(grid[:, 0])
    ax.imshow(np.digitize(raster, [100, 230]), vmin=0, vmax=2,
              cmap=ListedColormap(['#263e52','#c9d2da','#ffffff']),
              extent=(x,x+w,y,y+h), origin='lower', interpolation='nearest')
    palette = dict(A='#8044bc', B='#e67b11', C='#2476c6', D='#009b76', BASE='#516882')
    for stage in data['stages']:
        key = stage['area']
        mask = (motion[:,0]-data['epoch'] >= stage['start_s']) & (motion[:,0]-data['epoch'] <= stage['end_s'])
        ax.plot(*motion[mask, 1:3].T, color=palette[key], lw=1.6, label=key if key!='BASE' else 'Roads + dock')
    for i, stage in enumerate(data['stages'][:-1],1):
        key = stage['area']
        px, py = dict(A=(-19,13.3), B=(21,13), C=(11,-12), D=(-12,-11))[key]
        ax.text(px,py,f'{i}  {key}',ha='center',va='center',weight='bold',color='white',
                bbox=dict(fc=palette[key],ec='white',boxstyle='round,pad=.34'))
    ax.scatter([-5.4],[-5.6],c='#11243b',edgecolors='white',marker='s',s=75,zorder=5)
    ax.scatter(motion[0,6],motion[0,7],marker='s',s=48,c='#c44131',zorder=5)
    ax.plot(motion[:,4],motion[:,5],color='#c44131',ls='--',lw=2)
    ax.legend(ncol=5, loc='upper center',bbox_to_anchor=(.5,-.06),frameon=False)
    ax.set_title('Recorded trajectory   /   FAST-LIO grid   (m)',loc='left',pad=10)
    bx = fig.add_subplot(grid[0,1])
    cx, cy = motion[0,6:8]
    mask = (abs(motion[:,1]-cx)<5)&(abs(motion[:,2]-cy)<2.5)
    bx.scatter(*motion[mask,1:3].T,s=4,c='#087c78')
    bx.add_patch(plt.Rectangle((cx-.35,cy-.35),.7,.7,color='#c44131'))
    bx.set(xlim=(cx-5,cx+5),ylim=(-1,2.5),xlabel='x (m)',ylabel='y (m)')
    bx.set_title('Static obstacle   /   local detour',loc='left')
    dx = fig.add_subplot(grid[1,1])
    if data['crossing'] or data['yields']:
        if len(data['crossing']) >= 2:
            a, b = data['crossing'][:2]
            hit = dict(t=a['t'], duration=b['t']-a['t'])
        else:
            hit = min(data['yields'], key=lambda row: row['min_cart_gap'])
        t = motion[:,0]-hit['t']
        m = (t>=-3)&(t<=hit['duration']+6)
        for col,label,color in [(8,'Requested','#d37b14'),(10,'Guard output','#117879')]:
            dx.plot(t[m],motion[m,col],lw=2,label=label,color=color)
        dx.axvspan(0,hit['duration'],color='#eeae77',alpha=.22)
        dx.legend(frameon=False,loc='lower right',fontsize=9)
    dx.set(xlabel='Seconds from yield onset',ylabel='m/s')
    dx.set_title('Crossing traffic   /   forward speed',loc='left')
    for panel in [ax,bx,dx]:
        panel.spines[['right','top']].set_visible(False)
        panel.tick_params(colors='#425c70',labelsize=9)
        panel.grid(alpha=.13)
    fig.text(.055,.918,'B2    /    Factory inspection',size=21,weight='bold',color='#142f47')
    order = ' > '.join(s['area'] for s in data['stages'])
    fig.text(.055,.866,'Plan     '+' > '.join(data['initial'])+'       |       Executed     '+order,
             size=12,color='#31536d')
    f = data['final']
    fig.text(.97,.916,f"{f['distance']:.2f} m     /     {f['seconds']:.1f} s",ha='right',size=17,color='#0b7974')
    fig.savefig(directory/'flight.png',dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('directory', type=Path)
    args = cli.parse_args()
    report, samples = summarize(args.directory)
    plot(args.directory, report, samples)
    print(json.dumps(report, ensure_ascii=False, indent=2))
