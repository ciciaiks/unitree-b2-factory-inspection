"""Reproducible publication figures for the B2 experiments."""
from pathlib import Path
import csv
import json
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
from matplotlib import pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, FancyArrowPatch
from matplotlib.colors import ListedColormap
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT/'docs/study'
FIG = STUDY/'figures'
PRIOR = ROOT/'docs/lio_plant'
FIG.mkdir(parents=True, exist_ok=True)
INK, MUTED = '#162f46', '#52677b'
BLUE, GREEN, RED, GOLD = '#24568f', '#00796f', '#b14537', '#b56813'
GREY = '#d6e0e7'
COLORS = dict(A='#7850a4', B=GOLD, C=BLUE, D=GREEN, BASE='#607789',
              wait='#dae1e7', charge='#9dca83')
FONTS = {f.name for f in font_manager.fontManager.ttflist}
CN = next((f for f in ['Microsoft YaHei','Noto Sans CJK SC','Noto Sans CJK JP','SimHei']
           if f in FONTS), 'DejaVu Sans')
mpl.rcParams.update({'font.family':CN, 'axes.unicode_minus':False, 'mathtext.fontset':'stix',
                    'axes.edgecolor':'#91a2b3','text.color':INK,'axes.labelcolor':INK,
                    'xtick.color':MUTED,'ytick.color':MUTED,'axes.titlecolor':INK,
                    'axes.spines.right':False,'axes.spines.top':False,
                    'font.size':10.5, 'pdf.fonttype':42, 'svg.hashsalt':'plant'})
plt.ioff()


def save(fig, stem, vector=False):
    fig.savefig(FIG/(stem+'.png'), dpi=170, facecolor='white')
    if vector:
        fig.savefig(FIG/(stem+'.pdf'), metadata={'CreationDate':None})
        svg = FIG/(stem+'.svg')
        fig.savefig(svg, metadata={'Date':None})
        svg.write_text(''.join(line.rstrip()+'\n' for line in svg.read_text(
            encoding='utf8').splitlines()), encoding='utf8',newline='\n')
    plt.close(fig)


def heading(fig, label, title, note):
    fig.text(.04,.959,label,weight='bold',color=GREEN,size=11,va='top')
    fig.text(.04,.906,title,weight='bold',size=18,va='top')
    fig.text(.96,.949,note,color=MUTED,size=10,ha='right',va='top')
    fig.add_artist(plt.Line2D([.04,.96],[.852,.852],color=GREY,lw=1))


def panel(ax, label, title):
    ax.set_title(f'({label})  {title}',loc='left',size=12,weight='bold',pad=11)
    ax.grid(axis='y',color=GREY,lw=.65)
    ax.set_axisbelow(True)


def architecture():
    fig = plt.figure(figsize=(15.6,10.2))
    ax = fig.add_axes([0,0,1,1], xlim=(0,156),ylim=(102,0))
    ax.axis('off')

    def rect(x,y,w,h,fc,ec='none',lw=.8):
        ax.add_patch(Rectangle((x,y),w,h,fc=fc,ec=ec,lw=lw))

    def tx(x,y,s,fs=11,c=INK,b=False,align='left',**kw):
        ax.text(x,y,s,ha=align,va='center',fontsize=fs,color=c,
                weight='bold' if b else 'normal',**kw)

    def arrow(points,c=INK,style='-',w=1.35):
        xx,yy = zip(*points)
        ax.plot(xx,yy,color=c,ls=style,lw=w,solid_capstyle='butt')
        a,b = points[-2:]
        ax.add_patch(FancyArrowPatch(a,b,arrowstyle='-|>',shrinkA=0,shrinkB=0,
                                     color=c,lw=w,mutation_scale=13,linestyle='none'))

    def block(x,y,title,lines,color):
        rect(x,y,28.8,12.6,'white',color,1)
        rect(x,y,.42,12.6,color)
        tx(x+1.6,y+2.65,title,13,color,True)
        for i,t in enumerate(lines):
            tx(x+1.6,y+6.35+i*3,t,10.5)

    tx(4,4.1,'全厂巡检系统的分层架构与反馈机制',21,INK,True)
    tx(152,4.3,'UNITREE  B2     /     ROS 2  HUMBLE     /     GAZEBO  CLASSIC',11,MUTED,True,'right')
    ax.plot([4,152],[7.6,7.6],lw=1.4,c=INK)
    for j,(y,name,eng,desc,color,bg) in enumerate([
        (10,'先验建图','MAPPING','地图更新时执行  ·  walklio',BLUE,'#f1f5fa'),
        (32,'厂区决策','DISPATCH','任务边界更新  ·  Windows / ROS 2',GREEN,'#eff7f5'),
        (54,'运动执行','CONTROL','在线控制  ·  walkik',GOLD,'#fbf6ee'),
        (76,'观测验收','EVALUATION','同步采样与独立核验',MUTED,'#f2f4f7')]):
        rect(3.8,y,145,20,bg)
        tx(6,y+2.65,f'{j+1:02d}    {name}   /   {eng}',12.2,color,True)
        tx(146 if j!=1 else 112,y+2.65,desc,10,color,False,'right')
    x = [6,42,78,114]
    rows = [
        [('传感器与时间对齐',['16 线点云、IMU','外参固定，逐点时间适配']),
         ('FAST-LIO2 状态估计',['IMU 传播与运动补偿','点面残差、迭代误差状态更新']),
         ('地图表达',['ikd-Tree 增量维护','高度筛选、射线投影、三值栅格']),
         ('可达性与路径代价',['欧氏距离变换、八邻域搜索','有向代价矩阵与转场折线'])],
        [('任务发布与闭环确认',['每次仅提交首项任务','序号、航点、完成回执']),
         ('滚动优化',['排列编码、顺序交叉、交换变异','精英保留与受限顺路插入']),
         ('可行性判定',['禁入区、封闭边、截止期','回桩距离与电量冗余']),
         ('任务与事件队列',['周期释放、事件分级','区域入口、出口和固定巡检段'])],
        [('区内覆盖执行',['A 环绕  /  B 定点读表','C 环绕与定点  /  D 沿线与定点']),
         ('局部通行决策',['静态绕行、横穿口等候','横向运动估计、扫掠净距保护']),
         ('速度与步态指令',['平面速度、对角小跑相位','世界锚点、样条摆动、解析逆解']),
         ('Gazebo 机器人与场景',['平面约束、关节位置控制','云台、RGB、激光和里程计'])],
        [('统计与可追溯记录',['事件工单、里程和模型电量','覆盖掩码、时间序列与关键帧']),
         ('覆盖判定',['针孔投影、可见性及距离筛查','连续三帧定点确认与读表']),
         ('观测配准',['RGB、里程计、云台关节','最近邻时间匹配，容差 95 ms']),
         ('独立运动核验',['Gazebo 模型位姿、速度指令','轨迹与轮廓净距，仅用于评估'])]]
    for row,(blocks,color) in enumerate(zip(rows,[BLUE,GREEN,GOLD,MUTED])):
        y = 15.5+row*22
        for a,(title,lines) in zip(x,blocks):
            block(a,y,title,lines,color)
        for i in range(3):
            a,b = x[i]+28.8,x[i+1]
            if row in (1,3):
                a,b = b,a
            if row!=3 or i!=2:
                arrow([(a,y+6.3),(b,y+6.3)],color)
    arrow([(128,94.1),(128,95.45),(20,95.45),(20,94.1)],MUTED,'--')
    arrow([(128,28.1),(128,37.5)],BLUE)
    arrow([(32,50.1),(32,59.5)],GREEN)
    arrow([(128,72.1),(128,81.5)],MUTED,'--')
    arrow([(115.8,72.1),(115.8,75),(102.5,75),(102.5,81.5)],GOLD)
    arrow([(121,59.5),(121,53),(56,53),(56,59.5)],RED,'--')
    tx(91,53,'  激光扫描与里程计  ',10,RED,align='center',backgroundcolor='white')
    arrow([(6,65.8),(1.9,65.8),(1.9,43.8),(6,43.8)],RED,'--')
    tx(38.4,19.4,'点云',9,BLUE,align='center')
    tx(74.4,19.4,'位姿',9,BLUE,align='center')
    tx(110.4,19.4,'栅格',9,BLUE,align='center')
    tx(38.4,41.4,'序列',9,GREEN,align='center')
    tx(74.4,41.4,'约束',9,GREEN,align='center')
    tx(110.4,41.4,'工单',9,GREEN,align='center')
    tx(38.4,63.4,'速度',9,GOLD,align='center')
    tx(74.4,63.4,'限速',9,GOLD,align='center')
    tx(110.4,63.4,'指令',9,GOLD,align='center')
    # Keep the independent audit out of the observation pipeline.
    tx(5,99,'图 1',11,INK,True)
    arrow([(16,99),(23,99)],INK)
    tx(24.5,99,'前向数据与控制指令',10)
    arrow([(53,99),(60,99)],RED,'--')
    tx(61.5,99,'传感反馈与任务回执',10)
    arrow([(89,99),(96,99)],MUTED,'--')
    tx(97.5,99,'独立审计数据',10)
    tx(151.5,99,'建图与日常巡检分阶段运行',10,MUTED,align='right')
    save(fig,'architecture',True)


def read(path):
    return [json.loads(s) for s in path.read_text(encoding='utf-8-sig').splitlines()]


def grid(ax):
    raster = np.asarray(Image.open(PRIOR/'coverage_plant_lio.pgm'))
    ax.imshow(np.digitize(raster,[100,230]), vmin=0,vmax=2,
              extent=(-31.5,31.1,-22.6,22.8),cmap=ListedColormap(['#405467','#dee6ec','#fafbfc']),
              interpolation='nearest')
    ax.set(xlabel='x  /  m',ylabel='y  /  m')


def mapping():
    fig = plt.figure(figsize=(14,8.2))
    heading(fig,'02   /   环境表征与图搜索','从激光惯性点云到厂区间有向距离','同一厂区   ·   激光扫描 10,479 次   ·   栅格分辨率 0.10 m')
    cloud = fig.add_axes([.03,.415,.44,.37])
    with (PRIOR/'coverage_plant_lio_3d.pcd').open('rb') as f:
        while True:
            row = f.readline()
            if row.startswith(b'DATA binary'):
                break
            if not row:
                raise ValueError('Requires binary XYZ PCD')
        x,y,z = np.frombuffer(f.read(),'<f4').reshape(-1,3).T
    # Orthographic oblique view in camera_init coordinates.
    ix = np.argsort(z)
    h = cloud.scatter((x-.47*y)[ix],(.21*x+.46*y+z)[ix],c=z[ix],vmin=-.5,vmax=7,
                      s=.26, linewidths=0,cmap='viridis',rasterized=True)
    cloud.axis('off')
    cloud.set_title('(a)  配准点云的斜投影',loc='left',weight='bold',size=12,pad=10)
    cb = fig.colorbar(h,cax=fig.add_axes([.092,.388,.282,.011]),orientation='horizontal')
    cb.set_label('建图坐标系高度 z  /  m',size=9)
    cb.ax.tick_params(labelsize=8)
    plan = fig.add_axes([.525,.305,.438,.486])
    grid(plan)
    plan.set_title('(b)  栅格与有向转场路径',loc='left',weight='bold',size=12,pad=10)
    data = json.loads((PRIOR/'transfers.json').read_text())
    for k, points in data['paths'].items():
        if k.split('-')[0] != k.split('-')[1]:
            plan.plot(*np.array(points).T,color=BLUE,lw=1.05,alpha=.46)
    for k, points in data['segments'].items():
        plan.plot(*np.array(points).T,color=COLORS[k],lw=1.38)
        u,v = data['labels'][k]
        plan.text(u,v,k,color='white',ha='center',va='center',weight='bold',
                  bbox=dict(boxstyle='circle,pad=.2', fc=INK, ec='white'))
    plan.scatter(-5.4,-5.6,color=RED,marker='s',s=45,zorder=5)
    plan.text(-4.8,-6.2,'桩',color=RED,weight='bold')
    matrix = fig.add_axes([.082,.056,.318,.19])
    labels = ['BASE','A','B','C','D']
    d = np.zeros((5,5))
    with (PRIOR/'transfers.csv').open(encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            d[labels.index(r['from']), labels.index(r['to'])] = float(r['distance_m'])
    matrix.imshow(d,aspect='auto',cmap='Blues',vmin=0,vmax=42)
    for (i,j),m in np.ndenumerate(d):
        matrix.text(j,i,f'{m:.2f}',color='white' if m>22 else INK,ha='center',va='center',size=9)
    matrix.set(xticks=range(5),yticks=range(5),xticklabels=labels,yticklabels=labels)
    matrix.tick_params(length=0,labelsize=9)
    matrix.set_title('(c)  行为出发区，列为到达区  /  m',loc='left',weight='bold',size=11,pad=8)
    notes = fig.add_axes([.518,.04,.434,.185])
    notes.axis('off')
    for i,(a,b) in enumerate([('占用与未知','深灰为占用，浅灰为未知，两者均排除在通行域外。'),
                              ('区间路径','蓝线连接出口与入口，彩色线为各厂区内固定覆盖路线。'),
                              ('非对称性','C 区入口与出口分离，C→B 为 2.84 m，B→C 为 11.94 m。'),
                              ('同区复检','C、D 复检需先从出口返回入口，故相应对角元为正。')]):
        notes.text(0,.93-i*.25,a,weight='bold',color=GREEN,fontsize=10)
        notes.text(.19,.93-i*.25,b,fontsize=10)
    save(fig,'mapping')


def gait(folder):
    rows = read(folder/'joints.jsonl')
    names = rows[0]['names']
    t = np.array([r['t'] for r in rows[1:]])
    q = np.array([r['q'] for r in rows[1:]])
    motion = np.loadtxt(folder/'motion.tsv',skiprows=1)
    mask = (motion[:,0] < t[-1]) & (motion[:,10] > .55) & (abs(motion[:,11]) < .06)
    idx = np.flatnonzero(mask)
    segments = np.split(idx,np.flatnonzero((np.diff(idx)>1)|(np.diff(motion[idx,0])>.25))+1)
    best = max(segments,key=lambda k:motion[k[-1],0]-motion[k[0],0])
    ok = (t>=motion[best[0],0]) & (t<=motion[best[-1],0])
    t,q = t[ok], q[ok]
    epoch = read(folder/'schedule.jsonl')[0]['t']
    fig = plt.figure(figsize=(13,6.8))
    heading(fig,'03   /   运动控制','对角小跑的关节反馈与足端运动','分级组首段出发   ·   前 55 s 中最长连续直行窗口')
    a,b,c = fig.add_axes([.07,.525,.565,.22]), fig.add_axes([.07,.13,.565,.22]),fig.add_axes([.714,.265,.25,.414])
    panel(a,'a','四腿大腿关节反馈')
    panel(b,'b','由两连杆正运动学重建的足端高度')
    panel(c,'c','大腿关节角相关矩阵')
    legs, angles, heights = ['FL','RR','FR','RL'], [], []
    for i,leg in enumerate(legs):
        u,v = (q[:,names.index(leg+'_'+j+'_joint')] for j in ('thigh','calf'))
        foot_z = -.35*(np.cos(u)+np.cos(u+v))
        heights.append((foot_z+.50)*1000)
        angles.append(u)
        style = dict(ls='--' if i%2 else '-',c=[BLUE,GREEN,RED,GOLD][i],lw=1.8,label=leg)
        a.plot(t-epoch,u,**style)
        b.plot(t-epoch,heights[-1],**style)
    a.set_ylabel('关节角  /  rad')
    a.legend(frameon=False,ncol=4,loc='upper right',bbox_to_anchor=(1,1.32),fontsize=9)
    b.set_ylabel('相对站姿高度  /  mm')
    b.set_xlabel('派发后时间  /  s')
    corr = np.corrcoef(angles)
    c.grid(False)
    c.imshow(corr, vmin=-1,vmax=1,cmap='RdBu')
    c.set(xticks=range(4),yticks=range(4),xticklabels=legs,yticklabels=legs)
    for (i,j),v in np.ndenumerate(corr):
        c.text(j,i,f'{v:.2f}',ha='center',va='center',c='white' if abs(v)>.62 else INK)
    fig.text(.832,.151,'左前 FL  /  右后 RR      右前 FR  /  左后 RL',ha='center',fontsize=10,color=MUTED)
    fig.text(.832,.10,'关节反馈反映姿态变化，不代表足底接触力。',ha='center',fontsize=9.6,color=MUTED)
    save(fig,'gait')
    metrics = dict(start=float(t[0]-epoch),end=float(t[-1]-epoch),count=len(t),legs=legs,
                   correlation=corr.round(5).tolist(),peak_mm=np.max(heights,axis=1).round(2).tolist())
    (STUDY/'gait.json').write_text(json.dumps(metrics,indent=2)+'\n',encoding='utf8',newline='\n')


def itinerary(name, ref, actual):
    family = '事件分级组' if name=='scored' else '原版动态组'
    fig = plt.figure(figsize=(14.2,8.3))
    heading(fig,'04   /   厂区任务调度',family+'的任务序列、里程与电量','相同地图与事件输入   ·   任务释放窗口 4,300 s')
    left,width = .103,.85
    top = fig.add_axes([left,.627,width,.145])
    distance = fig.add_axes([left,.36,width,.164])
    battery = fig.add_axes([left,.09,width,.164])
    limit = max(ref['metrics']['duration_s'],actual['metrics']['duration_s'])*1.018
    a = actual['metrics']
    for ax in (top,distance,battery):
        ax.set_xlim(0,limit)
        ax.set_xticks(np.arange(0,limit,500))
        ax.grid(axis='x',lw=.65,color=GREY)
        ax.set_axisbelow(True)
        ax.axvline(4300,c=MUTED,ls=':',lw=1)
        ax.tick_params(labelsize=9)
    top.set_yticks([1,0],['Windows','Gazebo'])
    top.set_ylim(-.55,1.55)
    top.set_title('(a)  区域访问与驻桩状态',loc='left',weight='bold',size=12,pad=12)
    labels = dict(A='酸罐', B='变电', C='制氧', D='泵房', BASE='回桩', wait='待命', charge='充电')
    top.legend(handles=[Rectangle((0,0),1,1,fc=col,label=labels[key]) for key,col in COLORS.items()],
                  bbox_to_anchor=(1,1.4),loc='upper right',ncol=7,frameon=False,fontsize=9,
                  handlelength=1.25, columnspacing=1.1)
    for idx, (label,run,ink,ls) in enumerate([('Windows',ref,MUTED,'--'),('Gazebo',actual,GREEN,'-')]):
        tx, dy, by = [],[],[]
        length = 0.
        for r in run['stages']:
            key,start,stop = r['target'],r['start'],r['finish']
            top.barh(1-idx,stop-start,left=start,height=.64,color=COLORS[key],ec='white',lw=.6)
            if key in 'ABCD' and stop-start>64:
                top.text((start+stop)/2,1-idx,key,color='white',weight='bold',ha='center',va='center',size=8)
            tx.extend([start,stop])
            dy.extend([length,length+r['meters']])
            by.extend([r['old'],r['bat']])
            length += r['meters']
        if idx:
            distance.plot(tx,dy,color=ink,lw=1.9,ls=ls,label=label,marker='o',ms=3)
            battery.plot(tx,by,color=ink,lw=1.9,ls=ls,label=label,marker='o',ms=3)
        else:
            distance.plot(tx,dy,color=ink,lw=1.6,ls=ls,label=label)
            battery.plot(tx,by,color=ink,lw=1.6,ls=ls,label=label)
    panel(distance,'b','累计执行里程')
    distance.set_ylabel('里程  /  m')
    distance.legend(loc='upper left',frameon=False,ncol=2,fontsize=9)
    distance.text(.99,.09,f"实跑 {a['distance_m']:,.2f} m   ·   {a['visits']} 次厂区访问   ·   {a['returns']} 次回桩",
                  ha='right',transform=distance.transAxes,color=GREEN,weight='bold',size=10)
    panel(battery,'c','任务边界电量估算')
    battery.axhline(25,c=GOLD,ls=':',lw=1)
    battery.axhspan(0,15,color='#faece9')
    battery.set(ylim=(0,109),ylabel='剩余电量  /  %',xlabel='相对派发时间  /  s')
    battery.set_yticks([0,25,50,75,100])
    battery.text(limit*.99,6.6,'固定储备 15%',color=RED,ha='right',va='center',size=9)
    for r in actual['changes']:
        if r['kind']=='battery':
            battery.scatter(r['t'],r['battery'],marker='D',c=RED,zorder=8,s=20)
            battery.annotate('电量修正', (r['t'],r['battery']),xytext=(-55,-5),
                             textcoords='offset points',color=RED,fontsize=9)
    fig.text(.955,.026,'点间连线仅辅助阅读，消耗和充电按任务边界结算。竖虚线标记停止释放新任务的时刻。',
             ha='right',fontsize=9,color=MUTED)
    save(fig,'schedule_'+name)


def motion_data(folder):
    s = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    m = np.loadtxt(folder/'motion.tsv', skiprows=1)
    m[:,0] -= s['epoch']
    return s,m


def area_plot(folder):
    summary,m = motion_data(folder)
    fig = plt.figure(figsize=(14,10))
    heading(fig,'05   /   区内覆盖','四个厂区的观测几何与实测轨迹','分级组   ·   每区首次到访   ·   世界坐标 / m')
    spec = fig.add_gridspec(2,2,left=.05,right=.96,top=.788,bottom=.092,hspace=.39,wspace=.11)
    paths = json.loads((PRIOR/'transfers.json').read_text())['segments']
    import sys
    sys.path.insert(0,str(ROOT/'src/b2_gazebo/scripts'))
    from plant_geometry import STOPS
    limits = {'A':(-29,-9,4,21.9),'B':(11,29,3,16),'C':(3,28,-22,-3.5),'D':(-22,-4,-20.7,-3)}
    for slot,(key,title) in enumerate(zip('ABCD',['酸罐区  /  分层环绕','变电站  /  双表定点',
                                                     '制氧站  /  环绕与设备定点','泵房  /  沿管线扫描与定点'])):
        ax = fig.add_subplot(spec[slot//2,slot%2])
        grid(ax)
        st = next(r for r in summary['stages'] if r['target']==key)
        pts = m[(m[:,0]>=st['start'])&(m[:,0]<=st['finish'])]
        ref = np.array(paths[key])
        k = np.argmin(np.linalg.norm(pts[:len(pts)//2,1:3]-ref[0],axis=1))
        ax.plot(*pts[k:,1:3].T,color=COLORS[key],lw=2.3,label='Gazebo 轨迹')
        ax.plot(*ref.T,ls='--',color='#1d2636',lw=.87,label='固定参考线')
        x0,x1,y0,y1 = limits[key]
        ax.set(xlim=(x0,x1),ylim=(y0,y1),xlabel='',ylabel='')
        ax.set_title(f'({key})   '+title,loc='left',fontsize=11.4,pad=9,weight='bold',color=COLORS[key])
        ax.tick_params(labelsize=8)
        if key=='B':
            marks = [(16.5,9.85),(25.3,9.85)]
        else:
            marks = [v[0] for name,v in STOPS.items() if name.startswith(key)]
        if marks:
            ax.scatter(*np.array(marks).T,s=46,c=RED,edgecolors='white',marker='D',lw=1,
                       label='设备观测位',zorder=8)
        if key=='D':
            ax.plot([-14.95,-8.95],[-7.71,-7.71],c='#f4c252',lw=3,label='待观测管段')
            ax.legend(loc='lower center',bbox_to_anchor=(-.23,-.26),ncol=4,fontsize=9,frameon=False)
    save(fig,'zones')


def avoidance(folder):
    from study import gaps
    s,m = motion_data(folder)
    ex = s['encounters']
    turn = next(r for r in ex if r['kind']=='box')
    gate = next(r for r in ex if r['kind']=='cart')
    cart,box = gaps(m)
    fig = plt.figure(figsize=(14.5,8.5))
    heading(fig,'06   /   局部通行','临时箱体绕行与横穿口让行','分级组   ·   首次相遇的轨迹与时间序列')
    grid_spec = fig.add_gridspec(2,2,left=.073,right=.958,top=.775,bottom=.11,hspace=.53,wspace=.24)
    a,b,c,d = [fig.add_subplot(grid_spec[i,j]) for i,j in [(0,0),(1,0),(0,1),(1,1)]]
    panel(a,'a','箱体附近的平面轨迹')
    panel(b,'b','静态障碍物外接圆净距')
    panel(c,'c','机器人与横穿体的位置变化')
    panel(d,'d','横穿口速度与矩形轮廓净距')
    t = m[:,0]-turn['start_s']
    mask = (t>=-3)&(t<=22)
    a.axhline(0,color=MUTED,ls='--',lw=1,label='原通道')
    a.plot(m[mask,1],m[mask,2],color=GREEN,lw=2.2,label='实测轨迹')
    a.add_patch(Rectangle((-11.35,-.35),.7,.7,fc=RED,alpha=.85,label='箱体'))
    for target in [0,6,11,16]:
        j = np.argmin(abs(t-target))
        x,y,h = m[j,1:4]
        R = np.array([[np.cos(h),np.sin(h)],[-np.sin(h),np.cos(h)]])
        p = np.array([[.56,.28],[.56,-.28],[-.56,-.28],[-.56,.28],[.56,.28]])@R+[x,y]
        a.plot(*p.T,color=BLUE,lw=1.15)
    a.set(xlim=(-17.5,-4.5),ylim=(-1.55,3.65),xlabel='x  /  m',ylabel='y  /  m')
    a.legend(ncol=3,loc='upper right',frameon=False,fontsize=9)
    b.plot(t[mask],box[mask],color=GREEN,lw=2)
    j = np.flatnonzero(mask)[box[mask].argmin()]
    b.scatter(t[j],box[j],color=RED,zorder=5)
    b.annotate(f'{box[j]:.3f} m',(t[j],box[j]),xytext=(16,22),textcoords='offset points',color=RED)
    b.set(xlabel='相对插入绕行点的时间  /  s',ylabel='净距下界  /  m',ylim=(0,None))
    t = m[:,0]-gate['start_s']
    mask = (t>=-3)&(t<=gate['waiting_s']+9)
    for ax in [c,d]:
        ax.axvspan(0,gate['waiting_s'],color='#f9e5c8',alpha=.75)
        ax.set_xlim(-3,gate['waiting_s']+9)
        ax.set_xlabel('相对开始等候的时间  /  s')
    c.plot(t[mask],m[mask,1]-11.5,color=BLUE,lw=2,label='机身 x − 11.5')
    c.plot(t[mask],m[mask,5],color=RED,lw=2,label='横穿体 y')
    c.axhline(0,ls=':',color=MUTED)
    c.legend(frameon=False,fontsize=9,ncol=2,loc='lower left')
    c.set_ylabel('相对中心线坐标  /  m')
    d.plot(t[mask],m[mask,10],c=GREEN,lw=2,label='保护后速度')
    d.set(ylim=(-.08,.80),ylabel='线速度  /  (m/s)')
    other = d.twinx()
    other.plot(t[mask],cart[mask],c=BLUE,ls='--',lw=1.7,label='矩形净距')
    other.set_ylabel('净距  /  m',color=BLUE)
    other.set_ylim(0,None)
    d.legend(handles=[d.lines[-1],other.lines[-1]],loc='upper right',ncol=2,frameon=False,fontsize=9)
    fig.text(.07,.028,'蓝色矩形为 1.12 × 0.56 m 机身包络。浅橙区间表示执行器等候，放行后仍可能受独立保险杠限速。',size=9.5,color=MUTED)
    save(fig,'avoidance')


def camera_series(folder):
    s,m = motion_data(folder)
    fig = plt.figure(figsize=(14,7.7))
    heading(fig,'07   /   外部观测','局部避障过程的独立影像记录','分级组   ·   固定相机   ·   时间相对于首次派发')
    for row, (side,kind,labels) in enumerate([
            ('west','box',['接近箱体','侧向绕行','返回原通道']),
            ('east','cart',['入口等候','横穿体经过','机器人通过'])]):
        e = next(x for x in s['encounters'] if x['kind']==kind)
        points = m[(m[:,0]>e['start_s']-2)&(m[:,0]<e['release_s']+18)]
        if row:
            center = points[(points[:,0]>e['start_s'])&(points[:,0]<e['release_s'])]
            targets = [e['start_s']+1,center[np.argmin(abs(center[:,5])),0],e['release_s']+5.7]
        else:
            targets = [e['start_s']+2.5,e['start_s']+6,e['start_s']+17.5]
        candidates = [(p,float(p.stem.split('-')[-1])-s['epoch']) for p in folder.glob(side+'-*.jpg')]
        for i,t in enumerate(targets):
            path,ts = min(candidates,key=lambda v:abs(t-v[1]))
            panel_ax = fig.add_axes([.038+.314*i,.49-.372*row,.297,.302])
            panel_ax.imshow(Image.open(path))
            panel_ax.set_title(f'{labels[i]}    /    {ts:.1f} s',size=11,loc='left',pad=6,weight='bold')
            panel_ax.axis('off')
    fig.text(.04,.054,'上排为西侧通道的静态箱体，下排为东侧横穿口的运动圆柱。两台观察相机均不参与避障控制。',color=MUTED,size=10)
    save(fig,'camera')


def routes():
    fig = plt.figure(figsize=(14.2,7.5))
    heading(fig,'08   /   跨周期运行','按出桩批次叠加的实际运动轨迹','颜色表示出桩批次   ·   每次抵达充电桩结束一个批次')
    for n,case in enumerate(['plant','scored']):
        s,m = motion_data(STUDY/case)
        ax = fig.add_axes([.055+n*.486,.176,.406,.58])
        grid(ax)
        start = 0
        batches = []
        for st in s['stages']:
            if st['target']=='BASE':
                batches.append((start, st['finish']))
                start = st['finish']
        for i,(t0,t1) in enumerate(batches):
            mask = (m[:,0]>=t0)&(m[:,0]<=t1)
            ax.plot(*m[mask,1:3].T,lw=1.6,alpha=.82,c=[BLUE,GOLD,GREEN,'#8555a3',RED,'#47758f'][i%6],
                    ls=['-','--','-.',':'][i%4],label=f'第 {i+1} 批')
        for k,(x,y) in {'A':(-19,13),'B':(21,13),'C':(10.8,-12),'D':(-12,-11)}.items():
            ax.text(x,y,k,ha='center',va='center',color='white',weight='bold',
                    bbox=dict(boxstyle='circle',fc=INK,ec='white'))
        ax.scatter(-5.4,-5.6,color=RED,marker='s',s=40,zorder=5)
        ax.legend(frameon=False,loc='upper center',bbox_to_anchor=(.5,-.134),ncol=4,fontsize=9)
        title = ['(a)  原版动态组','(b)  事件分级组'][n]
        ax.set_title(f"{title}     /     {s['metrics']['distance_m']:.2f} m",loc='left',weight='bold',size=12,pad=10)
    save(fig,'routes')


def render_all():
    architecture()
    mapping()
    ref = json.loads((STUDY/'windows/summary.json').read_text(encoding='utf8'))
    for case in ('plant','scored'):
        actual,_ = motion_data(STUDY/case)
        itinerary(case,ref[case],actual)
    base = STUDY/'scored'
    gait(base)
    area_plot(base)
    avoidance(base)
    camera_series(base)
    routes()
    link_audit()
    residuals(ref)


def link_audit():
    from check_connectors import obstacles, lower_bound, verify
    from study import table
    p = STUDY/'connector'
    table(p/'geometry.tsv',verify())
    m = np.loadtxt(p/'motion.tsv',skiprows=1)
    plant = STUDY/'plant'
    run = json.loads((plant/'summary.json').read_text(encoding='utf8'))
    stage = next(s for s in run['stages'] if s['origin']=='A' and s['target']=='D')
    accepted = next(r for r in read(plant/'execution.jsonl')
                    if r.get('accepted',{}).get('seq')==stage['seq'])
    before = [(-19,0)]
    for v in accepted['accepted']['path']:
        before.append(v[:2])
        if np.allclose(v[:2],(-5.4,-4.1)):
            break
    assert np.allclose(before[-1],(-5.4,-4.1))
    raw = np.loadtxt(plant/'motion.tsv',skiprows=1)
    old = raw[(raw[:,0]>=accepted['t']) & (raw[:,0]<=run['epoch']+stage['finish'])]
    old = old[:np.argmin(np.linalg.norm(old[:,1:3]-before[-1],axis=1))+1]
    table(p/'original.tsv',[dict(t=t,x=x,y=y) for t,x,y in old[:,:3]])
    after = [(-19,0)]+[v[:2] for v in read(p/'execution.jsonl')[0]['accepted']['path']]
    fig = plt.figure(figsize=(13.4,5.8))
    heading(fig,'09   /   独立转场复测','A 区出口至 D 区入口的局部连接修正','基础组原轨迹与独立复测   ·   仅比较连接段')
    a,b = fig.add_axes([.05,.17,.51,.53]),fig.add_axes([.645,.19,.32,.50])
    grid(a)
    a.set_xlim(-20,-4)
    a.set_ylim(-5.4,1.65)
    a.add_patch(Rectangle((-11.35,-.35),.7,.7,fc=RED,alpha=.85))
    a.plot(*np.array(before).T,ls='--',lw=1.9,c=RED,label='修正前参考')
    a.plot(*np.array(after).T,lw=3,c=GREEN,label='修正后参考')
    a.scatter(old[::5,1],old[::5,2],s=8,c=GOLD,label='基础组实测',zorder=4)
    a.scatter(m[::5,1],m[::5,2],s=7,c=INK,label='独立复测',zorder=4)
    a.set_title('(a)  厂区通道与箱体位置',loc='left',size=11.5,weight='bold',pad=9)
    a.legend(frameon=False,ncol=4,loc='lower center',bbox_to_anchor=(.48,-.33),fontsize=9)
    panel(b,'b','独立复测轨迹至最近非自由格中心的距离')
    stats = []
    for path,lab,col in [(PRIOR/'coverage_plant_lio.yaml','先验图',GREEN),
                          (ROOT/'src/b2_gazebo/maps/coverage_plant.yaml','场景图',BLUE)]:
        tree = obstacles(path)
        d = tree.query(m[:,1:3])[0]
        stats.append(dict(map=path.name,before_m=round(lower_bound(before,tree),4),
                     after_m=round(lower_bound(after,tree),4),
                     old_sample_min_m=round(tree.query(old[:,1:3])[0].min(),4),
                     sample_min_m=round(d.min(),4)))
        b.plot(m[:,0]-m[0,0],d,color=col,lw=1.65,label=lab)
    table(p/'clearance.tsv',stats)
    b.axhline(.8,ls='--',c=RED,lw=1.2,label='规划阈值')
    b.set(ylim=(0,5.5),xlabel='相对时间  /  s',ylabel='距离  /  m')
    b.legend(loc='upper right',frameon=False,ncol=3,fontsize=9)
    save(fig,'link')


def residuals(ref):
    """Match receipts by action, never align different itineraries by index."""
    from study import table
    fig = plt.figure(figsize=(13.7,6.5))
    heading(fig,'10   /   成本标定','同序列配对后的时间与里程偏差','各目的地累计差值   ·   Gazebo 减 Windows')
    axes = fig.subplots(1,2)
    fig.subplots_adjust(left=.076,right=.97,top=.736,bottom=.194,wspace=.225)
    areas = ['A','B','C','D','BASE']
    rows = []
    for case in ['plant','scored']:
        run = json.loads((STUDY/case/'summary.json').read_text(encoding='utf8'))
        def drives(data):
            return [r for r in data['stages'] if r['target'] in areas]
        offline,actual = drives(ref[case]),drives(run)
        if [r['target'] for r in offline] != [r['target'] for r in actual]:
            raise ValueError('Itineraries differ; per-leg pairing is not valid')
        for a,b in zip(offline,actual):
            rows.append(dict(case=case,seq=b['seq'],origin=b['origin'],target=b['target'],
                             windows_s=round(a['finish']-a['start'],5),gazebo_s=b['seconds'],
                             delta_s=round(b['seconds']-a['finish']+a['start'],5),
                             windows_m=round(a['meters'],5),gazebo_m=round(b['meters'],5),
                             delta_m=round(b['meters']-a['meters'],5)))
    table(STUDY/'paired.tsv',rows)
    for ax,k,label,title,lim in zip(axes,['delta_s','delta_m'],['a','b'],
            ['任务与回桩用时差 / s','任务与回桩里程差 / m'],[(-66,153),(-12,7)]):
        panel(ax,label,title)
        for i,(case,col,name) in enumerate([('plant',BLUE,'基础动态组'),('scored',GREEN,'事件分级组')]):
            values = [sum(r[k] for r in rows if r['case']==case and r['target']==a) for a in areas]
            x = np.arange(len(areas))+(i-.5)*.4
            ax.bar(x,values,.36,color=col,label=name,zorder=3)
            for u,v in zip(x,values):
                ax.annotate(f'{v:+.2f}',(u,v),textcoords='offset points',xytext=(0,4 if v>=0 else -4),
                            ha='center',va='bottom' if v>=0 else 'top',fontsize=8,color=col)
        ax.axhline(0,c=MUTED,lw=1)
        ax.set(ylim=lim,xticks=range(5),xticklabels=['A','B','C','D','回桩'])
    axes[0].legend(ncol=2,frameon=False,loc='upper left',fontsize=9)
    fig.text(.061,.052,'按目标区域归集转场和区内作业，回桩含对位与保持。每组均有五段回桩，驻桩待命与充电另计。',color=MUTED,size=10)
    save(fig,'residuals')


if __name__=='__main__':
    render_all()
