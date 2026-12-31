# B2 厂区级动态巡检

四区动态版与事件分级版均已接入 ROS 2 多周期调度。参见 [Windows 与 Gazebo 逐段对照](../docs/study/README.md)、[任务和能耗数据](../docs/study/comparison.tsv)及[交互报告](../docs/study/report.html)。八区和点任务仍是独立的离线示例。

**FAST-LIO 实测地图与事件分级版**可双击 [run_scored.bat](run_scored.bat)。[实验记录和配置说明](../docs/lio_plant/README.md) 包含实测地图、候选路线验证、紧急事件、顺路插入与等待升级规则。以下内容保留原版作为对照。

在 Windows 双击对应的批处理文件，仿真结束后浏览器自动打开本地交互报告。使用 Python 3.11，无需安装动态版依赖，无需联网或启动 ROS。配置修改后关闭已在 Excel 打开的输出 CSV，再重新运行。打开过的报告需刷新。

| 入口 | 命令 | 数据与输出 |
|---|---|---|
| [run_plant.bat](run_plant.bat) | python dynamic.py --plant | A–D 四区，读取 zones.csv、plant_events.json，输出 output/plant |
| [run.bat](run.bat) | python dynamic.py | 默认 A–H 八区，读取 zones.csv、dynamic.json 中的 events，输出 output/dynamic |
| [run_stress.bat](run_stress.bat) | python dynamic.py --stress | 密集周期实验，读取 stress_zones.csv，其他参数与八区相同，输出 output/stress |
| [run_points.bat](run_points.bat) | python scheduler.py | 原点位版，沿用 tasks.csv、config.json、overrides.csv 和 output 根目录 |

### 看懂回放

先试四区版。报告默认选中首个紧急事件，点事件条、下拉框或上一步和下一步逐帧查看。仿真时钟采用分和秒。左侧是同一时刻、同一位置在本次事件生效前计算的剩余计划，右侧是应用该事件后的计划。每轮只承诺执行第一步，后续变化可查底部实际记录。若同时处理多个事件，以本决策时刻最后一帧为准。封路后若未影响当前计划，两侧可以相同。

四区示例中，第 55 秒 C 区发出紧急任务，D 区结束后先去 C。C 到 B 封路后改去 A。B 关闭后暂停派工，恢复开放后继续。电量修正至 22% 后先回桩充电再去 C。地图仅画厂区访问顺序，实际转场代价以 CSV 为准。

每个输出目录都有独立的 report.html，可单独复制。events.csv 保存触发与处理时间、变更前后计划。execution.csv 包含逐步起止时刻、转场和覆盖里程、电量、最低返程需求、权重、截止时间。priorities.csv 是各事件处理后的任务状态。distances.csv 为初始有向距离矩阵。convergence.csv 是决策时各代的目标值，只有一个候选时无需迭代，无法排完当前队列时目标值留空。各次运行会覆盖同一场景的这些文件。

### 修改输入

- zones.csv 每行一个不可拆分的固定巡检任务。id 为唯一字母或数字，name 为中文名。in_x、in_y 是入口，out_x、out_y 是出口，inside_m、service_s、energy_pct 是内部固定里程、秒数、耗电百分点。priority 是可编辑的基础权重。first_due_s 是第一轮截止时间。完成任务后，下次截止时间为完成时刻加 period_s，提前 lead_s 秒发布。要求 0 < lead_s < period_s。逾期任务保留，完成后重新起算周期。压力版使用独立表。
- roads.csv 中 from、to、distance_m 为前一厂区出口到下一厂区入口的有向转场距离，可写 BASE 表示充电桩。单位米，X 永久禁用该方向。未指定按曼哈顿距离估计，不从其他区推算绕行路径。双向封路需两条记录。增删厂区时同步更新道路和事件。
- dynamic.json 中 base 为固定桩坐标，map_centers 仅控制示意图标记。speed_mps 为转场速度，transfer_pct_per_m 为转场每米耗电百分点，battery_pct 为初始电量，reserve_pct 为返航保底，return_factor 为返程能耗冗余系数，low_pct 为强制回桩阈值。回桩后在低电量或后续任务需要补能时用 charge_s 秒模拟充满，桩上待命不扣电。
- duration_s 为停止发新任务的仿真时刻，不是强制中断时刻。当前动作完成后收尾返航，结束时间可能更晚。已发布待办包括尚未到截止时间的任务。报告的按时次数仅在完成的任务中统计。
- 普通和压力版修改 dynamic.json 中的 events。四区版只改 plant_events.json 的事件列表。所有事件按 at 从小到大处理，时刻为从仿真开始经过的秒数。示例见下表。

| 事件 | JSON |
|---|---|
| 插入紧急巡检，要求从触发时刻起 400 秒内完成 | {"at":55,"kind":"urgent","zone":"C","within_s":400} |
| 暂停进入，换成 open 恢复 | {"at":530,"kind":"close","zone":"B"} |
| 封闭 C 到 B，换成 unblock 恢复 | {"at":340,"kind":"block","from":"C","to":"B"} |
| 将下一决策点的剩余电量校正为 22% | {"at":1880,"kind":"battery","pct":22} |

### 调度原理与边界

1. 离散事件仿真。整段转场和区内固定覆盖视为一个原子动作，返航、充电也各自不可中断。在任务边界处理新事件，桩上待命会被事件唤醒。事件预先写入文件，优化器不会读取未来事件。某区有待办时，新报警合并为一次紧急访问，取更早截止时间。没有待办时直接插入新访问。
2. 以区域排列编码。每次以当前出口为起点，继承上轮剩余顺序，联合最近邻、优先级和随机初始化。沿用锦标赛、OX、交换变异、精英保留和停滞重启。优先挑选当前能做的紧急任务，冻结未开放厂区，跳过当前不可通行的边。没有可做任务时回桩，满足条件后重新调度。
3. 动态权重为 priority × (1 + 3u²)，紧急任务另加 60。u 为 1 减去剩余宽裕时间与周期之比，截断到 0–2。宽裕时间为截止时刻减当前时刻再减区内耗时。先最小化未排入计划的可调度任务数，再最小化预计总秒数 + 6 × 耗电百分点 + 各任务动态权重 × (0.12 × 从当前到完成的秒数 + 3 × 超期秒数) 之和。系数为实验设定。截止时间为软约束，报告记录逾期。
4. 每次出发前要求完成转场和区内覆盖后电量至少达到 reserve_pct + return_factor × 返程距离 × transfer_pct_per_m。若更新后当前位置的返程道路或电量已经不满足约束，停止仿真并显示原因，不能将此结果作为可执行路线。
5. A–D 区的固定成本来自 docs/images/coverage_full/full.jsonl 单圈分段。分别取 736.9–1006.5、483.8–583.4、193.4–442.5、10.9–107.6 秒的时间差与里程差，使用近似出入口。桩位为 (-5.4, -5.6)。未将公共道路中心线覆盖列为独立任务。E–H、转场距离、周期和电量均为实验设定。仿真假设区内执行成功，不验证图像覆盖、真实电池或实时安全。旧版点位最大里程、时长限制不作用于新版。
6. 在 offline_ga 内运行 python -m unittest -v 复现默认数据的测试。修改演示参数可能改变预期路线。

---

# B2 离线巡检调度

Windows 双击 run_points.bat，或在此目录运行 python scheduler.py。已在 Python 3.11 和 Matplotlib 3.7.2 上测试。缺少绘图库可执行 python -m pip install matplotlib。无需 ROS。修改后保存文件再运行，先关闭 Excel 中打开的输出文件。运行成功才使用本次结果，每次覆盖 output 同名文件。默认示例回归测试用 python -m unittest -v，修改示例后部分断言可能不再适用。

## 输入

- tasks.csv 每行一个必访任务，id 唯一。x、y 单位米。service_s 包括检测、环视等停留时间。priority 为任意正数，越大则每秒迟到代价越高。earliest_s 是最早开始秒数，提前抵达就等待。deadline_s 是最晚完成秒数，从本轮出发计时。默认允许迟到，config.json 中 hard_deadlines 改为 true 后禁止迟到。所有任务都按时完成时，调整优先级不会改变该路线分数。CSV 请保存成 UTF-8。
- config.json 的 start 为出发位置，charger 为固定充电站，分别使用 START 和 BASE。默认从 [0,0] 出发，最终回到 [0,-6]。如从充电站出发，把两个坐标设为相同，并同步维护距离。算法不会移动充电站。A1、B1、C1、D1 沿用原项目坐标，其他点位和充电站均为示例。
- overrides.csv 每行指定一个有向点对的完整通行距离（米），如 A1,B1,42。反向需要另写，允许不对称。X 表示没有可通行路径，例如 B2,C1,X。若仅一条道路封闭而仍可绕行，填绕行后的全程。不能小于直线距离。未指定时使用 |Δx|+|Δy|，假设能沿正交道路通行。不会自动检查障碍物，也不会从其他任务点推导最短路。可将 Nav2 规划路径相邻采样点的欧氏距离逐段求和后填入。更换坐标需同步更新覆盖值。可填写所有 START 到任务、任务之间和任务到 BASE 的距离。output/distances.csv 是生成的完整矩阵，仅供核查。图中的连线仅表示顺序。

## 电量与评分

battery_pct 和 reserve_pct 为起始、保留电量。行走每米扣 move_pct_per_m 个百分点，等待和服务每秒扣 idle_pct_per_s 个百分点。行走秒数为距离除以 speed_mps。每个任务完成后须满足

剩余电量 ≥ reserve_pct + return_factor × 该点到 BASE 的通行距离 × move_pct_per_m

默认 20% 保底，返程估算另加 25%。例如距站 40 m 时至少需要 32.5%。系数用于检查，实际仿真返程只扣一次预计消耗。总里程 max_distance_m 和总时长 max_time_s 都包括回站。模型只检查任务完成点和终点，未模拟途中突发情况、坡度和转向额外耗电。实机使用前需校准并加入在线监控。

可行方案优先，其次最小化 J。weights 对应总时长/时长上限、耗电/可用电量、加权迟到秒数/delay_reference_s。权重和为 1。不可行方案根据归一化违约量排序。采用锦标赛选择、OX 交叉、交换变异和两个精英。改进版加入最近邻、优先级排序及其扰动，停滞 10 代后替换下一代中约 20% 的子代为随机排列。两种算法均加入固定顺序。seed 控制随机性。

## 查看输出

- recommendation.txt 从固定顺序、普通 GA 和改进 GA 中推荐可行且 J 最小的一条。未找到可行解不代表数学上无解。程序不会下发任务或自动拆分充电。
- summary.csv 对比三种方案。steps.csv 逐站查看到达、等待、完成、剩余电量以及 margin_pct 返程余量。负值表示违反电量约束。不可达的候选不计算完整指标。
- dashboard.png 显示固定与改进路线、两算法收敛及改进方案电量。history.csv 保存各代最优可行 J，第 0 代为初始种群。
