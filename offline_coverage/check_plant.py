"""Audit one FULL patrol from JSONL /coverage/status messages or ROS launch output."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
from scipy.ndimage import distance_transform_edt

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT/'src/b2_gazebo'
sys.path.insert(0,str(PKG/'scripts'))
from plant_geometry import STOPS, DOCK, parked, plant_route
from ab_geometry import wrap


def records(path):
    with path.open(encoding='utf-8',errors='replace') as f:
        for line in f:
            pos = line.find('{"task": "FULL"')
            if pos < 0:
                continue
            row,_ = json.JSONDecoder().raw_decode(line[pos:])
            yield row
            if row['phase']=='DONE':
                return


def grid():
    raw = (PKG/'maps/coverage_plant.pgm').read_bytes().split(b'255\n',1)[1]
    return np.flipud(np.frombuffer(raw,np.uint8).reshape(940,1260))


def clearance(free,xy):
    x,y = np.floor((xy+[31.5,23.5])/.05+1e-8).astype(int).T
    if np.any((x<0)|(x>=free.shape[1])|(y<0)|(y>=free.shape[0])):
        return 0.
    return float(distance_transform_edt(free)[y,x].min()*.05)


def audit(rows):
    if not rows or rows[-1]['phase']!='DONE':
        raise ValueError('No complete FULL circuit in this log')
    first,end = rows[0],rows[-1]
    for key in ('distance','index','frames','seconds','pct','ground_by_tank',
                'oxygen_by_tank','pipe','road','oxygen'):
        if (np.diff(np.array([r[key] for r in rows],float),axis=0)<0).any():
            raise ValueError(f'Nonmonotone {key}, check log for mixed runs')
    path = np.array([DOCK[:2]]+[g[:2] for g in plant_route()])
    ref = np.vstack([np.linspace(a,b,2+int(np.linalg.norm(a-b)/.01))
                     for a,b in zip(path,path[1:])])
    free = grid()==254
    observed = np.array([r['xyz'][:2] for r in rows])
    result = dict(seconds=end['seconds'],distance=end['distance'],frames=end['frames'],
                  start_ok=parked(first['xyz']),docked=end['docked'] and parked(end['xyz']),
                  position_error_m=end['dock_error'],
                  heading_error_deg=round(np.degrees(wrap(end['xyz'][2]-DOCK[2])),2),
                  reference_clearance_m=round(clearance(free,ref),3),
                  observed_clearance_m=round(clearance(free,observed),3),
                  missed_stops=[key for key in STOPS if not end['stations'].get(key)],
                  ground_by_tank=end['ground_by_tank'],wall=end['pct'][1:],
                  meters=end['meters'],oxygen_by_tank=end['oxygen_by_tank'],
                  pipe=end['pipe'],road=end['road'])
    return result


def chart(rows,dst):
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.collections import LineCollection
    mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei','Noto Sans CJK SC','SimHei'],
                         'axes.unicode_minus':False,'text.color':'#18314c'})
    end = rows[-1]
    fig = plt.figure(figsize=(14,8),facecolor='#f6f8fb')
    ax = fig.add_axes([.035,.10,.625,.805])
    ax.imshow(grid()!=254,extent=(-31.5,31.5,-23.5,23.5),origin='lower',
              cmap=ListedColormap(['white','#cfd9e4']),interpolation='nearest')
    ink,blue,mint,orange,purple = '#193755','#1768bd','#067e70','#be4c15','#7856bb'
    colors = {'A':orange,'B':blue,'C':purple,'D':mint}
    xy = np.array([r['xyz'][:2] for r in rows])
    segments = np.stack((xy[:-1],xy[1:]),axis=1)
    lines = [colors.get(r['phase'].split('-')[0],'#607892') for r in rows[1:]]
    ax.add_collection(LineCollection(segments,colors=lines,linewidths=2))
    for key,(p,_) in STOPS.items():
        ax.scatter(*p,s=40,c=colors[key[0]] if end['stations'][key] else '#dd2222',
                   zorder=4,edgecolor='white',linewidth=.9)
    ax.scatter([16.5,25.3],[9.85,9.85],s=46,c=blue,edgecolor='white',zorder=4)
    ax.scatter(*DOCK[:2],s=170,marker='*',c=ink,zorder=5)
    ax.text(-4.2,-5.95,'充电桩',fontsize=10,weight='bold')
    for x,y,label in [(-18,22.32,'A  酸罐区'),(18,20.5,'B  变电站'),
                      (19.6,-21.5,'C  制氧站'),(-17,-21.65,'D  泵房与管线')]:
        ax.text(x,y,label,ha='center',va='center',size=12,color=colors[label[0]],weight='bold')
    for x,y,txt in [(-23,-13,'检修库'),(22,-7,'压缩机房'),(21.6,15.6,'继保室')]:
        ax.text(x,y,txt,ha='center',va='center',fontsize=10)
    ax.plot([22,27],[21,21],color=ink,lw=2)
    ax.text(24.5,21.55,'5 m',ha='center',fontsize=9)
    ax.axis('off')
    fig.text(.047,.934,'B2 全厂巡检实测轨迹',fontsize=21,weight='bold')
    fig.text(.047,.056,'里程计采样连线    /    圆点为定点观测位    /    灰蓝线为公共道路和转场    /    北向上',fontsize=10,color='#536882')
    fig.text(.688,.913,'充电桩  →  D  →  C  →  B  →  A  →  充电桩',fontsize=13,weight='bold')
    fig.text(.688,.837,f"{end['distance']:.2f} m     {end['seconds']:.1f} s",fontsize=21,color=ink)
    err=end['dock_error']*100
    fig.text(.688,.785,f"回桩位置误差 {err:.1f} cm    /    同步图像 {end['frames']:,} 帧",fontsize=11)
    def stops(zone):
        flags=[b for k,b in end['stations'].items() if k.startswith(zone)]
        return f'{sum(flags)}/{len(flags)}'
    a,b,c=end['pct']
    sections=[
        ('D   泵房与管线',f"定点 {stops('D')}    管线 {end['pipe']:.1f}%"),
        ('C   制氧站',f"定点 {stops('C')}    氧罐采样环 {end['oxygen']:.1f}%"),
        ('B   变电站','表窗读数    '+ '    /    '.join(k or '缺失' for k in end['meters'])),
        ('A   酸罐区',f'地面 {a:.1f}%    下壁 {b:.1f}%    上壁 {c:.1f}%'),
        ('公共道路',f"十字主路中心线 {end['road']:.1f}%")]
    for i,(label,desc) in enumerate(sections):
        y=.685-i*.137
        fig.text(.688,y,label,color=colors.get(label[0],ink),fontsize=13,weight='bold')
        fig.text(.688,y-.05,desc,fontsize=11)
    fig.text(.688,.048,'覆盖率按指定目标采样统计，未评估缺陷检出率。',fontsize=9,color='#536882')
    fig.savefig(dst,dpi=155)
    plt.close(fig)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log',type=Path)
    parser.add_argument('--chart',type=Path)
    args = parser.parse_args()
    data = list(records(args.log))
    print(json.dumps(audit(data),indent=2))
    if args.chart:
        chart(data,args.chart)
