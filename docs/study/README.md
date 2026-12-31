# 多周期工厂巡检实验手册

[研究说明与主要结论](../../README.md) · [交互式报告](report.html) · [两组对照表](comparison.tsv) · [逐段偏差](paired.tsv) · [图件](figures)

## 看一次完整的事件处理

下载 `report.html` 后在浏览器打开。所有轨迹、图表和图像嵌在文件内，可断网浏览。默认定位分级组首次决策。选择 110.9 s 的 B 区报警可见 B 提到 C 前面，选择 2,107.3 s 的 B 区补拍可见 C 后追加 B。上方两条色带共用时间轴，可点击或拖动。执行回执表按行跳到结束时刻，机载相机列表按原图时间定位。选择横穿口或西侧绕行可对照外部相机、保护速度与采样净距。

## Windows 参考实验

使用 Python 3.11，从仓库根目录运行。准备依赖后，单独生成 Windows 离线参考不需要 ROS。

```powershell
python -m pip install numpy scipy matplotlib pillow pyyaml
python integration/study.py --windows
```

| 输出目录 | 输入定义 | 访问次数 | 里程 / m | 历时 / s |
|---|---|---:|---:|---:|
| [plant_original](windows/plant_original) | 原始四区示例转场与服务参数 | 12 | 1,199.79 | 4,355.79 |
| [plant](windows/plant) | 六事件，更新为先验图转场和区内成本 | 11 | 1,201.68 | 4,300.00 |
| [scored](windows/scored) | 十三事件，分级模式与先验图转场 | 12 | 1,320.82 | 4,466.39 |

第一行保留原版，后两行才与 Gazebo 配对。Windows 输出各有 `report.html`、距离表、决策前后计划、逐次执行、优先度和收敛记录，分级组另含 `tickets.csv`。运行 [run_scored.bat](../../offline_ga/run_scored.bat) 也可单独打开原 Windows 分级实验。地图和服务成本改变会同时影响到期时刻及闭环任务数量。比较不同平台前必须固定这两项。

## VMware 内复现

实验环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。使用具备显示和 OpenGL 渲染能力的会话，即使不启动客户端，相机也需要图形渲染。仓库包含 B2 模型、场景、FAST-LIO2 源码和仿真所需的 Livox 消息包。在已安装 Humble 并已初始化 rosdep 的环境中执行以下准备步骤。

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-scipy python3-pil python3-yaml \
  python3-matplotlib fonts-noto-cjk ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-xacro ros-humble-pcl-ros ros-humble-pcl-conversions
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

### 从存档地图开始

依次运行需要的案例。每个命令创建独立目录，输出其路径及完成后的证据位置。默认仅本机通信，ROS 域 86，Gazebo 端口 11586。需要 GUI 时在对应命令末尾添加 `gui:=true`。同一仿真内只保留一个底盘控制源。

```bash
B2_CASE=plant bash integration/run.sh
B2_CASE=scored bash integration/run.sh
B2_CASE=connector bash integration/run.sh
```

- 默认不设置 `B2_CASE` 时保留[单轮道路补巡](../joint/README.md)。选择 plant 或 scored 才会使用多周期执行器、采集固定相机图像、按访问重置观测状态并处理充电。
- 本次长实验分阶段启动 [sim.sh](../../integration/sim.sh) 和 [cycles.py](../../integration/cycles.py)，分级组与基础组分别使用独立 ROS 域 87、88 和独立 Gazebo 端口。旁观相机由 `B2_CAMERAS=1` 开启。入口脚本已整合预检、启动、日志提取和汇总。并行复现时分别设置不同的 `B2_TRIAL_DOMAIN` 和 `B2_TRIAL_PORT`。
- 每次都检查先验图、场景参考图和候选路线。当前多周期入口还会核验四条修改后的连接段。原基础组第 12 段在 A→D 修正前采集，实际航点在 [execution.jsonl](plant/execution.jsonl) 的 `accepted.path` 中。现在重新运行使用修正路径。独立连接段模式从 A 出口启动，只到 D 入口。
- 事件触发时间相对于调度节点就绪时刻。仿真启动准备时间、传感器调度、小车起始相位和机器负载可能影响实际回执，不要求每次逐秒一致。运行目录默认在临时目录中，长期保存时复制整个 `patrol-*` 目录。

### 可选的重新建图

```bash
B2_CASE=scored bash integration/run.sh --map
```

脚本从世界原点启动 [plant_lio.launch.py](../../src/b2_gazebo/launch/plant_lio.launch.py)，由[巡游控制器](../../offline_coverage/plant_lio_tour.py)完成建图路线，经 `/save_lio_map`、`/save_lio_pcd` 保存新地图，再计算距离表和候选路线。重新建图可能使通行域改变。本次对照实验直接使用[既有先验](../lio_plant)，没有计入建图用时。

外部地图只支持本厂区且原点、朝向和尺度一致的情形。将 `B2_PRIOR_DIR` 指向地图目录，执行 `python3 offline_coverage/plant_matrix.py "$B2_PRIOR_DIR/coverage_plant_lio.yaml" --world-to-map 0 0 0` 生成关联文件。若检查失败，应核对坐标、障碍、未知格与出入口，不能直接用直线填补断路。复核本仓库结果前清除自定义地图环境变量。

## 证据索引与计量定义

| 文件 | 内容 |
|---|---|
| [基础组](plant) 和 [分级组](scored) 的 `schedule.jsonl` | `t` 为 ROS 时钟秒。首行给出 epoch。依次记录事件到达、周期释放、决策应用、任务序号与候选解、回执、驻桩与完成状态 |
| `execution.jsonl` | 实际接收的有序路径、临时绕行点、等待及放行、每次访问的档案目录和观测汇总。用 seq 关联调度与执行 |
| `motion.tsv` | 原始时钟、机身 x / y / yaw、小车与箱体 x / y、保护前后线速度及角速度指令。单位为 s、m、rad、m/s 和 rad/s。标称 10 Hz，非等间隔 |
| `joints.jsonl` | 首行关节名称，后续为启动后前 55 s 范围的带时间戳关节位置，单位 rad。仅保存步态分析用的开头片段 |
| `guard.txt` | 从启动日志按运动记录起止时刻筛出的保护器状态变化。过期条数为日志计数 |
| `east-*.jpg`、`west-*.jpg` | 外部观察相机原帧，文件名编码任务序号与绝对仿真秒。共 222 张 |
| 访问子目录 | 每次任务的独立 `patrol.jsonl`、按情况记录的 `images.jsonl`、原始 PNG 和采样档案。两组共 115 张机载关键帧，覆盖统计另用 17,995 帧在线观测 |
| `stages.tsv`、`changes.tsv` | 相对派工时间、序号、起讫、回执里程、电量、要求、有效截止与事件前后计划。电量为模型值，`latency` 衡量触发至边界应用的等待 |
| `observations.tsv`、`encounters.tsv` | 每次区域验收与避障触发窗口。空值代表指标不适用。`crossed` 只描述沿原方向通过障碍横坐标的判据 |
| `summary.json`、[gait.json](gait.json) | 分项汇总、待办、工单、时间开销、净距与步态分析指标 |
| [connector](connector) | 独立 A→D 修正段运行及双图检查。`original.tsv` 来自基础组第 12 段截取，`motion.tsv` 来自单独一次仿真 |
| [SHA256SUMS](SHA256SUMS) | 本次三次 Gazebo 运行的原始记录校验值，在本目录使用 `sha256sum -c SHA256SUMS` 复核 |

## 分析和回归测试

按原始记录重建实验表和报告前，确保未设置其他地图路径。Windows 使用微软雅黑，Linux 推荐安装 Noto CJK。以下程序从根目录执行，重建输出会覆盖同名派生文件，保留原始证据。

```powershell
python integration/study.py
python integration/paper.py
python integration/dashboard.py
python -m unittest discover -s integration
python -m unittest discover -s offline_ga
python -m unittest discover -s offline_coverage
python -m unittest discover -s src/b2_gazebo/test
```

[分析入口](../../integration/study.py)核验完成标记、返桩、事件内容与次序、任务序号及回执，只有本次两组下发序列分别与离线参考一致时，[绘图程序](../../integration/paper.py)才按序计算配对偏差。图件包含当前存档特有的首次相遇和 A→D 片段。评估一次新实验使用 `python3 integration/study.py --run <本次证据目录>`，无需替换存档。另行更改事件表或任务集合后，需要保留该次配置配套复核。
