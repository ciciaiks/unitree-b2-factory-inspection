# B2 全厂 FAST-LIO2 建图与事件分级调度实验

本页记录先验图的生成及离线实验。[多周期 Gazebo 对照](../study/README.md)复用本目录地图，逐次记录实际调度、运动与取景。

本文保留建图与离线推演的实验口径。后续 [Gazebo 联调](../joint/README.md) 已在相同先验地图上执行修正路线，另行记录两轮实跑里程、覆盖、避障和回桩结果。

## 运行入口

Windows 双击 [run_scored.bat](../../offline_ga/run_scored.bat)，或者在项目根目录执行以下命令。报告支持离线切换事件，展示事件发生时刻、处理时刻、变更前后计划、地图上的转场路径和离散事件推演记录。

```powershell
python offline_ga/scored.py --roads docs/lio_plant/transfers.csv
python -m unittest discover -s offline_ga
```

[交互报告](../../offline_ga/output/scored_map/report.html) · [任务事件明细](../../offline_ga/output/scored_map/tickets.csv) · [调度变化](../../offline_ga/output/scored_map/events.csv) · [离线执行](../../offline_ga/output/scored_map/execution.csv) · [分数配置](../../offline_ga/event_policy.json)

原来的 run.bat 和 run_plant.bat 仍可用于旧版对照。直接运行 scored.py 而不传 --roads 时使用旧的离线示例距离。新入口要求完整的距离矩阵，不能用直线填补未知通道。地图或厂区出入口改变后应重新生成矩阵。

## 1　地图采集与检查

使用 VMware Ubuntu 22.04、ROS 2 Humble、Gazebo Classic、walklio 模型、同一份 coverage_plant.world 几何和 FAST-LIO2。建图采用独立 ROS 域和 Gazebo 端口，物理步长保留 0.002 s，更新率上限调至 1100。控制器沿原始全厂参考航点巡游，不停留读表。巡游使用 Gazebo 平面里程计跟踪参考点，FAST-LIO 用激光和 IMU 估计位姿并生成点云。没有把 Gazebo 真值障碍写入实测栅格。

- [三维点云](coverage_plant_lio_3d.pcd) 来自 10,479 次扫描，体素去重后 662,686 点。[二维栅格](coverage_plant_lio.pgm) 由 3,876 帧点云投影，[配置](coverage_plant_lio.yaml) 中分辨率为 0.10 m。原始地图和点云的 Windows 与 Ubuntu 副本哈希相同。
- [巡游日志](tour.log) 记录 491 个航点，最后两列为收到的最近一次 FAST-LIO 平面位置。日志首列是本次启动的仿真计时，包含起步前等待时间，不能用作区内服务时间。回到原点附近时，平面里程计约为 (−0.049, 0.000) m，FAST-LIO 约为 (−0.078, 0.017) m。两个样本未时间同步，不能由此推断全程定位精度。
- 本次按起点 (0,0)、初始航向 0 使用单位坐标变换。未知格保留为不可通行。建筑内部仍有未观测空间。三维点云、原始二维栅格与候选路线独立保存。

![建图和候选巡检轨迹](prior.png)

## 2　转场路线与区内路线

固定桩和 A、B、C、D 共五个节点。按 0.80 m 栅格中心净距过滤已知自由空间，用八邻域 Dijkstra 求出口到入口路径。对角移动要求两侧相邻格均可通行。20 个不同节点有向转场均连通，另保留同区出口到入口的距离。转场矩阵与路径分别保存在 [transfers.csv](transfers.csv) 和 [transfers.json](transfers.json)。

原固定全厂路线在 A、B 区未通过。B 区保留两块表的观测位置，从南通道往返。A 区保留罐体目标顺序，移动部分观测位置并在不通处绕行。原地图的占用点和未知区域均未擦除。[候选路线](candidate.json) 在原始 FAST-LIO 栅格上检查的最小净距为 0.806 m，在 Gazebo 参考栅格上为 0.838 m。另以每 2 mm 采样、扣除 1 mm 插值界限复查到 FAST-LIO 非自由格中心的距离，下界约 0.805 m。

净距指参考中心轨迹到栅格中心的距离。余量很小，不代表实际机身可通过。离线阶段只检查几何路线。相机覆盖和转弯结果见后续联调，实机通行仍未验证。A 区几何路线增加 63.95 m，B 区增加 0.40 m。调度仿真在旧日志成本上叠加里程变化，按里程比估算时间、能耗，未模拟额外转向延时和公共道路补巡。仅供离线实验。

在项目根目录可重建并检查结果，依赖 NumPy、SciPy、Pillow、PyYAML、Matplotlib。地图生成时首先报告原路线、只改 B 区方案的不通过位置，最后检查完整候选路线。

```powershell
python offline_coverage/plant_matrix.py docs/lio_plant/coverage_plant_lio.yaml --world-to-map 0 0 0
python offline_coverage/check_prior.py docs/lio_plant/coverage_plant_lio.yaml --world-to-map 0 0 0 --candidate docs/lio_plant/candidate.json
python offline_coverage/check_prior.py src/b2_gazebo/maps/coverage_plant.yaml --world-to-map 0 0 0 --candidate docs/lio_plant/candidate.json
```

## 3　事件如何得分

常规厂区按周期和截止时间调度，不使用 zones.csv 的 priority 字段参与分级版优化。事件的基础分由类型决定，可在单条事件中通过 score 覆盖。以下分值是本次实验参数。

| 类型 | 分数 | 决策 |
|---|---:|---|
| safety | 100 | 停止该次离散事件仿真并记录原因 |
| alarm / abnormal | 95 / 85 | 先处理可执行的高分任务，同分先处理截止早的任务 |
| missed / recheck | 70 / 55 | 进入常规队列，在超期情况相同时优先减少高分任务的响应时间 |
| photo / routine | 30 / 15 | 合并同区任务，或寻找代价足够小的插入位置 |
| 新类型 | 0–100 自定 | 显式提供分数和厂区后按相同规则处理，缺分且无规则时标为待人工分级 |

禁入、道路封闭、电量校正、开放与恢复在可行性判断之前生效。它们的分数用于界面标识，不能通过调低分数解除限制。safety 也不等同于真实机器人的急停功能。转场和区域覆盖作为一个不可中断动作，执行期间事件在下一个边界处理，计时从事件发生时开始。

新事件写入 event_policy.json 的 events 数组。例如第二项为未预先定义的新事件。更换场景也可使用 --policy 指定独立配置文件。

```json
[
  {"at":45,"kind":"alarm","zone":"B","within_s":360},
  {"at":670,"kind":"仪表反光复查","zone":"B","score":32}
]
```

## 4　顺路处理规则

先解码强制约束、周期任务与常规事件。比较剩余不可排数、超期数、累计超期秒数、常规事件加权响应时间和总里程。对 80 分及以上的可行任务先按分值和时限处理。区域本身没有永久高分。

低于 50 分的任务若已在计划内，可合并到该次区域覆盖中，默认不增加额外服务时间。否则逐一尝试插入已有路线。对原转场 i → j，插入 k 的增加转场为 d(i,k) + d(k,j) − d(i,j)。增加时间还包括 k 区完整覆盖时间。默认最多增加 12 m 转场、300 s 时间。必须保证返程余量，不增加原任务迟到、不插在紧急任务前、不新增充电停靠。不能顺路就保留，累计等待 900 s 后至少升至 50 分。若存在截止时间，剩余时间小于预计转场、区内服务及 60 s 缓冲之和时至少升至 80 分。

这些条件在每个决策点重新评估，之前计划插入的任务可能因新事件而延后。报告区分了候选计划和实际执行。游离于调度之外的未分类反馈保留人工复核，不能当作自动解决。

## 5　本次结果

首轮从桩出发的初始计划为 D → C → B → A → 桩。95 分 B 报警和 85 分 C 异常同时待处理时，先访问 B。D 补拍因禁入、返航和充电延后，等待后从 30 升至 50 分。A 环境复查和 B 仪表反光复查同区合并。后续 B 补拍在 C 回桩前插入，新增转场 5.54 m，另有 B 区内部 42.66 m 和约 100.54 s 服务时间。

这是一组已知地图上的离散事件推演。12 次已完成巡检均按本次模型的截止时间完成，7 条已分级请求完成，1 条未分级反馈待人工复核。停止发新任务时 B、C、D 仍有待办。Windows 与 VMware 上的 execution.csv 和 tickets.csv 逐字节相同。该结果不能证明全部任务完成，也不能代表 Gazebo 中已沿新路线跑完动态巡检。
