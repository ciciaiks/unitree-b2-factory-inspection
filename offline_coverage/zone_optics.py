"""Static optical feasibility study for factory_v2. Never sends a motion command."""
import csv
import sys
import xml.etree.ElementTree as ET
import numpy as np
from pilot import Yard, ROOT, grid, MAP, CONFIG
from pathlib import Path

OUT = Path(__file__).resolve().parent/'optics'
SOURCE = ROOT/'src/b2_gazebo'
sys.path.insert(0, str(SOURCE/'tools'))
import gen_map_from_world as exporter

V2 = np.array([[-24.6,9.3],[-14.4,9.3],[-24.6,15.3],[-14.4,15.3]])
WIDE = np.array([[-23.5,10],[-14.5,10],[-23.5,16.9],[-14.5,16.9]])
H, F, SIZE, MIN_PX = 1., 960., .05, 10
R, BASE, ORBIT = 2.34, 2.5, 3.45
PITCHES = (-45, 0, 50)  # up positive; independent exposures
B = np.array([[18,5],[18,7],[16.5,7],[16.5,9.85],[16.5,12.5],
              [25.3,12.5],[25.3,9.85],[25.3,7],[18,7],[18,5]])


def wider_world():
    """Write a separate static Gazebo test fixture. No changes to the launch defaults."""
    tree = ET.parse(SOURCE/'worlds/factory_v2.world')
    w = tree.find('world')
    w.set('name', 'coverage_wide')
    for m in list(w.findall('model')):
        if m.get('name').startswith('dyn_'):
            w.remove(m)
    for i,(p,q) in enumerate(zip(V2,WIDE),1):
        pose = w.find(f"model[@name='acid_tank_{i}']/pose")
        assert np.allclose(np.fromstring(pose.text, sep=' ')[:2],p)
        pose.text = f'{q[0]} {q[1]} 0 0 0 0'
    for item in w.find("model[@name='acid_bund']/link"):
        p = item.find('pose')
        vals = p.text.split()
        if vals[1] == '18.9':
            vals[1] = '21.4'
        elif vals[1] == '12.2':
            vals[1] = '13.45'
            item.find('geometry/box/size').text = '0.24 16.1 0.96'
        p.text = ' '.join(vals)
    # Relocate the original lamp clear of the new aisle.
    for item in w.find("model[@name='boundary_and_security']/link"):
        pose = item.find('pose')
        if pose is not None and pose.text.startswith('-25 19'):
            pose.text = pose.text.replace('-25 ', '-28.8 ', 1)
    path = OUT/'coverage_wide.world'
    tree.write(path,encoding='utf-8',xml_declaration=True)
    exporter.main(['--world',str(path),'--out-dir',str(OUT),'--name',path.stem,'--resolution','0.05'])
    return path.with_suffix('.yaml')


def arc(center, start, end):
    deg = np.linspace(start,end,abs(end-start)+1)
    return center + ORBIT*np.column_stack((np.cos(np.radians(deg)), np.sin(np.radians(deg))))


def plans():
    narrow = np.array([[-19,5],[-19,6.6],[-21,7.7],[-21.2,9.3],[-21,10.9],
                       [-22,12.3],[-21,13.7],[-21.2,15.3],[-21,17.5],
                       [-18,17.5],[-17.8,15.3],[-18,13.7],[-17,12.3],
                       [-18,10.9],[-17.8,9.3],[-18,7.7],[-19,6.6],[-19,5]])
    wide = np.vstack(([-19,5],[-19,10],arc(WIDE[0],0,90),arc(WIDE[2],-90,-450),
                      arc(WIDE[0],90,360),arc(WIDE[1],180,90),arc(WIDE[3],-90,270),
                      arc(WIDE[1],90,-180),[-19,10],[-19,5]))
    return narrow,wide


def sample(path, step):
    d = np.r_[0,np.linalg.norm(np.diff(path,axis=0),axis=1).cumsum()]
    t = np.linspace(0,d[-1],int(np.ceil(d[-1]/step))+1)
    return np.column_stack([np.interp(t,d,v) for v in path.T]), d[-1]


def check(yard, path):
    pts,length = sample(path,.01)
    x,y = yard.pixels(pts).T
    clearance = yard.clearance[y,x]
    i = clearance.argmin()
    print('length, min grid clearance, location',round(length,2),round(clearance[i],3),pts[i])
    assert clearance[i] >= .80-1e-8
    assert yard.reachable[yard.nodes(path[[0,-1]])].all()
    return length,clearance[i]


def targets(centers, north):
    pts = grid((-27.85,-8.15,5.65,north-.15),.1,.05)
    dist = np.linalg.norm(pts[:,None]-centers,axis=2).min(axis=1)
    pts = pts[(dist>BASE)&(dist<=BASE+1.)]
    floor = np.column_stack((pts,np.zeros(len(pts))))
    # Sample the cylindrical sidewall, not its inaccessible top and base.
    a = np.radians(np.arange(0,360,3))
    n = np.column_stack((np.cos(a),np.sin(a)))
    bands = []
    for lo,hi in ((.42,2.),(2.,6.4)):
        z = np.linspace(lo,hi,1+int(np.ceil((hi-lo)/.15)))
        bands.append(np.vstack([np.column_stack((c+R*n,np.full(len(a),h)))
                                for c in centers for h in (z[:-1]+z[1:])/2]))
    return [floor,*bands]


def visible(p, yaw, pts, centers, pitches):
    """On-axis pixel proxy with surface foreshortening, plus rectangular frustum."""
    delta = pts - [*p,H]
    horizontal = np.linalg.norm(delta[:,:2],axis=1)
    d2 = horizontal**2 + delta[:,2]**2
    is_floor = pts[:,2] == 0
    idx = np.linalg.norm(pts[:,None,:2]-centers,axis=2).argmin(axis=1)
    normals = (pts[:,:2]-centers[idx])/R
    incidence = np.where(is_floor,H,-(delta[:,:2]*normals).sum(axis=1))
    good = (F*SIZE*incidence >= MIN_PX*d2)
    front = delta[:,0]*np.cos(yaw)+delta[:,1]*np.sin(yaw)
    side = -delta[:,0]*np.sin(yaw)+delta[:,1]*np.cos(yaw)
    inside = np.zeros(len(pts),bool)
    for pitch in np.radians(pitches):
        z = front*np.cos(pitch)+delta[:,2]*np.sin(pitch)
        v = -front*np.sin(pitch)+delta[:,2]*np.cos(pitch)
        inside |= (z>.1)&(np.abs(side)<=z)&(np.abs(v)<=.5625*z)
    good &= inside
    # Only floor targets can be hidden by a plinth. Sidewall self-occlusion
    # follows from the positive surface-normal test. Check all other tanks.
    for k,c in enumerate(centers):
        t = np.clip(((c-p)*delta[:,:2]).sum(axis=1)/np.maximum(horizontal**2,1e-12),0,1)
        gap2 = ((p-c+t[:,None]*delta[:,:2])**2).sum(axis=1)
        good &= ((idx==k)&~is_floor)|(gap2>=R*R-1e-9)
        t = np.maximum(t,1-.42/H)
        good &= ~is_floor|(((p-c+t[:,None]*delta[:,:2])**2).sum(axis=1)>=BASE**2)
    return good


def trial(centers,path,bands,step,pitches,lead=0):
    pts = np.vstack(bands)
    seen = np.zeros(len(pts),bool)
    poses = []
    track = sample(path,step)[0]
    for (x,y),motion in zip(track,np.gradient(track,axis=0)):
        p = np.array([x,y])
        vec = centers-p
        k = np.linalg.norm(vec,axis=1).argmin()
        if np.linalg.norm(vec[k])>4.5:
            continue
        yaw = np.arctan2(*vec[k,::-1])
        nearby = np.flatnonzero(~seen & (np.sum((pts[:,:2]-p)**2,axis=1)<4.81**2))
        side = np.sign(vec[k,0]*motion[1]-vec[k,1]*motion[0])
        down = yaw + np.radians(lead)*side
        floor = nearby[nearby<len(bands[0])]
        wall = nearby[nearby>=len(bands[0])]
        seen[floor] |= visible(p,down,pts[floor],centers,[-45])
        seen[wall] |= visible(p,yaw,pts[wall],centers,pitches[1:])
        poses.append([x,y,np.degrees(yaw),np.degrees(down),k+1])
    masks = np.split(seen,np.cumsum(list(map(len,bands)))[:-1])
    return masks,poses


def save_table(name,header,rows):
    with (OUT/name).open('w',encoding='utf-8',newline='') as f:
        w = csv.writer(f,delimiter='\t')
        w.writerow(header)
        w.writerows(rows)


def run():
    OUT.mkdir(exist_ok=True)
    yards = [Yard(MAP),Yard(wider_world())]
    print('B')
    b_length,_ = check(yards[0],B)
    cases,rows,missions = [],[],[]
    for label,yard,centers,path,north in zip(['A_v2','A_wide'],yards,[V2,WIDE],plans(),[18.9,21.4]):
        print(label)
        length,gap = check(yard,path)
        s,base,a,b = yard.nodes([CONFIG['start'],CONFIG['charger'],path[0],B[0]])
        for task,route,local in [('AB',[s,a,b,base],length+b_length),
                                 ('A',[s,a,base],length),('B',[base,b,base],b_length)]:
            transit = sum(yard.distances(u)[v] for u,v in zip(route,route[1:]))
            total = local+transit
            missions.append([label,task,round(local,2),round(transit,2),round(total,2),
                             round(total*CONFIG['move_pct_per_m'],2),round(total/.45,1)])
        bands = targets(centers,north)
        settings = [(.8,PITCHES[:2],0),(.4,PITCHES,0),(.8,PITCHES,0)]
        if label=='A_wide':
            settings.append((.8,PITCHES,45))
        for step,pitches,lead in settings:
            masks,poses = trial(centers,path,bands,step,pitches,lead)
            row = [label,round(length,2),round(gap,3),step,str(pitches),lead,len(poses),
                   *[round(m.mean()*100,2) for m in masks]]
            print(row)
            rows.append(row)
        save_table(label+'_views.tsv',['x_m','y_m','wall_world_yaw_deg','floor_world_yaw_deg','tank'],np.round(poses,4))
        cases.append((yard,centers,path,bands,masks,north))
    for label,path in zip(['A_v2','A_wide','B_v2'],[*plans(),B]):
        save_table(label+'_path.tsv',['x_m','y_m'],np.round(sample(path,.1)[0],4))
    save_table('metrics.tsv',['case','length_m','clearance_m','spacing_m','pitch_deg','floor_lead_deg','view_locations',
                              'ground_pct','wall_low_pct','wall_upper_pct'],rows)
    save_table('B_v2_views.tsv',['x_m','y_m','camera_world_yaw_deg','pitch_up_deg','target_x','target_y','target_z'],
               [[x,9.85,180,round(np.degrees(np.arctan2(.83,1.505)),2),round(x-1.505,3),9.85,1.83] for x in (16.5,25.3)])
    save_table('missions.tsv',['case','task','local_m','transit_m','total_m','motion_only_pct','travel_s_at_0.45'],missions)
    return cases


def chart(cases):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D
    from matplotlib import font_manager
    font = next((f for f in ['Microsoft YaHei','Noto Sans CJK SC','SimHei']
                 if f in {s.name for s in font_manager.fontManager.ttflist}),None)
    def lang(zh,en):
        return zh if font else en
    plt.rcParams.update({'font.family':font or 'DejaVu Sans','axes.unicode_minus':False,
                         'text.color':'#172e45','font.size':11})
    fig,axs = plt.subplots(1,3,figsize=(16,6.8))
    fig.subplots_adjust(left=.035,right=.985,top=.81,bottom=.16,wspace=.09)
    fig.text(.03,.935,lang('B2 分区巡检   /   从相机能看清的范围规划路线',
                          'B2  /  Planning from inspection targets'),size=20,weight='bold')
    fig.text(.03,.88,lang('静态离线推算    ·    蓝线为机器人参考轨迹    ·    A 统计罐基外 1 m 地带    ·    B 仅指定表窗',
                          'Static geometry   /   blue route   /   A: 1 m around plinths   /   B: panel targets'),color='#4b6675')
    for i,ax in enumerate(axs):
        yard = cases[i%2][0]
        ax.imshow(yard.free,origin='lower',extent=(-31.5,31.5,-23.5,23.5),
                  cmap=ListedColormap(['#35495d','#f0f3f7']),interpolation='nearest')
        ax.set_xlim((-28.6,-7.4) if i<2 else (7.4,28.6))
        ax.set_ylim(3.7,21.85)
        ax.tick_params(labelsize=8,length=0,pad=4,colors='#688098')
        ax.set_xticks([-28,-24,-20,-16,-12,-8] if i<2 else [8,12,16,20,24,28])
        ax.set_yticks([4,8,12,16,20])
        for spine in ax.spines.values():
            spine.set_visible(False)
        if i<2:
            _,centers,path,bands,masks,_ = cases[i]
            for state,color in [(False,'#f3b36b'),(True,'#62ceb4')]:
                ax.scatter(*bands[0][masks[0]==state,:2].T,c=color,marker='s',s=4.4,linewidths=0)
            for j,(x,y) in enumerate(centers):
                ax.text(x,y,'T'+str(j+1),color='white',weight='bold',ha='center',va='center')
            label = [lang('A  现有布局 · 中间通道','A  Current / centre aisle'),
                     lang('A  加宽试验 · 逐罐绕行','A  Wider / tank orbits')][i]
            stat = f'{sample(path,.1)[1]:.1f} m   /   '+lang('地面','floor')+f' {masks[0].mean():.1%}'
        else:
            path = B
            for j,x in enumerate([16.5,25.3]):
                ax.scatter(x,9.85,c='#bd4536',s=60,edgecolors='white',zorder=6)
                ax.annotate('',(x-1.505,9.85),(x,9.85),
                            arrowprops=dict(color='#bd4536',arrowstyle='-|>',lw=2))
                ax.text(x-3.5,9.85,'M'+str(j+1),ha='center',va='center',color='white',weight='bold')
            label = lang('B  现有布局 · 两处读表','B  Current / meter stops')
            stat = '32.6 m   /   '+lang('2 个候选站位','2 candidate stops')
        ax.plot(*path.T,lw=1.8,color='#2154c2',zorder=4)
        ax.scatter(*path[0],s=56,marker='D',color='#152d58',edgecolors='white',zorder=6)
        ax.set_title(label+'\n'+stat,fontsize=12,pad=10,weight='bold')
    keys = [('#62ceb4','s',lang('地面达到像素门槛','Floor passes')),
            ('#f3b36b','s',lang('地面未覆盖','Missed floor')),('#35495d','s',lang('占用','Occupied')),
            ('#152d58','D',lang('出入口','Gate')),('#bd4536','o',lang('读表位','Meter stop'))]
    fig.legend(handles=[Line2D([],[],marker=m,ls='none',ms=9,color=c,label=l) for c,m,l in keys],
               loc='lower center',bbox_to_anchor=(.5,.025),ncol=5,frameon=False)
    fig.savefig(OUT/'routes.png',dpi=140)
    plt.close(fig)


if __name__=='__main__':
    chart(run())
