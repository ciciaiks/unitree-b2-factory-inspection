# Unitree B2 全厂覆盖巡检

单台 B2 从固定充电桩出发，巡检泵房、变电站、制氧站和酸罐区，补巡公共道路后回桩。厂区内使用固定的观测路线。厂区之间由遗传算法选择下一个任务，收到事件后在厂区出口更新计划。

**本次 VMware 实测**使用同一厂区之前采集的 FAST-LIO2 先验地图，在 Gazebo Classic 中连续执行两轮巡检。初始计划为 **D → C → B → A → 桩**。D 区作业期间收到 B 区 95 分报警和 C 区 85 分异常，两轮均实际改为 **D → B → C → A → 公共道路 → 桩**。报警来自可重复的事件脚本。机器狗的运动、相机读数和回执来自仿真运行。

[两轮实测与原始数据](docs/joint/README.md) · [地图与离线调度实验](docs/lio_plant/README.md) · [事件配置](integration/events.json) · [运行入口](integration/run.sh)

![第二轮实测轨迹、绕障和横穿口速度](docs/joint/revised/flight.png)

## 验收结果

| 指标 | 第一轮 · 预测停车 | 第二轮 · 增加横穿口等候 |
|---|---:|---:|
| 实际里程 / 仿真用时 | 612.24 m / 1,358.3 s | 612.17 m / 1,364.2 s |
| C、D 定点 / B 区读数 | 13/13 · 236、418 | 13/13 · 236、418 |
| 酸罐地面与罐壁、氧罐、横管的采样覆盖 | 各 100% | 各 100% |
| 道路中心线投影视场覆盖 | 99.57% | 99.57% |
| 临时箱体绕行 / 最小外接圆净距 | 2 次 / 0.532 m | 2 次 / 0.529 m |
| 小车与机身矩形的最小采样净距 | **−0.258 m，轮廓重叠** | **1.214 m** |
| 回桩位置误差 / 估算剩余电量 | 0.031 m / 32.92% | 0.029 m / 32.92% |
| 记录的有效图像帧 / 保存的关键帧 | 4,593 / 21 | 4,436 / 21 |

第二轮有 468/470 个道路样本进入视场。按箱体实际占地复核，4 个点被压在箱下，其中 2 个虽满足投影条件却不可见。保守统计为 **466/470**，箱体移走后仍需复查。另有 1 条未分级事件留待人工判断。

第一轮发现横穿车辆在路边停留后重新起步，单靠预测停车会让机器人停在通道内。第二轮在已标注的横穿口增加雷达放行条件。两轮保留相同地图、临时箱体、小车运动规则和调度事件。小车起始相位随 Gazebo 时钟变化，两次运行属于场景复测，不能用来推断避障成功率。

| B 区 M01 | B 区 M02 | D 区泵组 | C 区机组 |
|---|---|---|---|
| ![读表一](docs/joint/revised/M01.png) | ![读表二](docs/joint/revised/M02.png) | ![泵组](docs/joint/revised/D-P1.png) | ![机组](docs/joint/revised/C-M1.png) |

## 系统架构

```mermaid
flowchart TD
    L["walklio · 16 线激光 + IMU"] --> F["FAST-LIO2 · 位姿与配准点云"]
    F --> P["PCD 点云 / PGM + YAML 栅格"]
    P --> G["净距检查 · 八邻域 Dijkstra · 区内路线修正"]
    G --> S["厂区调度 · ScoredDispatch"]
    E["/mission/event · 事件队列"] --> S
    S -->|/mission/task| R["固定航点跟踪 · 云台取景"]
    R -->|/mission/result| S
    R -->|/cmd_vel| B["预测保险杠"]
    B -->|/cmd_vel_safe| W["Gazebo · walkik · 平面运动与关节步态"]
    W -->|/scan + /odom| O["局部绕行 · 横穿口等候"]
    O --> R
    W -->|/scan + /odom| B
    W -->|RGB + 关节 + 里程计| V["投影视场 · 连续帧读表 · 定点验收"]
    V --> A["覆盖统计 / 原始帧 / 运行报告"]
    W -->|仅核验| T["Gazebo 模型位姿记录"]
    T --> A
```

建图与巡检分两个阶段运行。建图阶段从世界原点出发，巡检阶段按对齐后的世界坐标从桩出发。巡检使用仿真平面里程计 `/odom` 跟踪航点。FAST-LIO 的 `/Odometry` 用于建图，当前没有进行巡检阶段的在线点云重定位。Gazebo 的 `/gazebo/model_states` 只供审计节点记录，调度器和避障器不读取小车真值。

## 运行

### Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11

在已安装 ROS 2 Humble、已初始化 rosdep 的 Ubuntu 图形会话中，从仓库根目录运行。无 Gazebo 客户端时，相机仍需要可用的显示和 OpenGL 渲染。项目包含 FAST-LIO2 源码、仿真用 Livox 消息包和 B2 模型。

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-scipy python3-pil python3-yaml \
  python3-matplotlib fonts-noto-cjk ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-xacro ros-humble-pcl-ros ros-humble-pcl-conversions
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
bash integration/run.sh
```

默认使用[存档先验地图](docs/lio_plant)，先分别检查 FAST-LIO 栅格和场景参考栅格。希望观看 Gazebo 时运行 `bash integration/run.sh gui:=true`。脚本创建单独的临时目录，打印日志路径，结束后保留 `patrol-*/` 下的记录和图表。需要长期保存时将该目录复制到持久存储。默认仅本机通信，使用域 86、端口 11586。可设置 `B2_TRIAL_DOMAIN` 和 `B2_TRIAL_PORT` 避开其他仿真。同域只运行一个底盘控制源。

### 从头建图或替换地图

```bash
# 同一厂区重新巡游、保存地图、生成调度输入，然后启动巡检
bash integration/run.sh --map

# 或仅重算已有地图的转场矩阵和候选航点
export B2_PRIOR_DIR="$HOME/my-plant-map"
python3 offline_coverage/plant_matrix.py "$B2_PRIOR_DIR/coverage_plant_lio.yaml" --world-to-map 0 0 0
bash integration/run.sh
```

`--map` 启动 [plant_lio.launch.py](src/b2_gazebo/launch/plant_lio.launch.py) 和[巡游控制器](offline_coverage/plant_lio_tour.py)，用 `/save_lio_map`、`/save_lio_pcd` 保存至新目录。新图可能因传感器时序不同而发生变化。仅支持本厂区、原点和航向已对齐的地图。转换不符、转场不连通、候选路线检查失败时应停止派工，核查坐标和补扫盲区。本次实测按阶段启动，先验图来自前次巡游，未在两轮之间重新建图。

### Windows 离线复核

```powershell
python -m pip install numpy scipy matplotlib pillow pyyaml
python offline_ga/scored.py --roads docs/lio_plant/transfers.csv
python integration/report.py docs/joint/revised
python -m unittest discover -s integration
python -m unittest discover -s offline_ga
python -m unittest discover -s offline_coverage
python -m unittest discover -s src/b2_gazebo/test
```

双击 [run_scored.bat](offline_ga/run_scored.bat) 可查看多周期事件回放。离线场景包含封路、禁入、补拍、低电量和充电。Gazebo 本轮使用[单轮事件表](integration/events.json)，两种实验的任务数、能耗和计时需分开比较。

## 算法与实现

### 1. 从先验地图得到可执行的厂区任务

[激光适配器](src/b2_gazebo/scripts/b2_lio_adapter.py) 整理点云字段和 IMU 输入。FAST-LIO2 输出配准点云用于[三维累积](src/b2_gazebo/scripts/b2_lio_cloud_accum.py)，同时用 LIO 位姿和原始三维点云[投影二维栅格](src/b2_gazebo/scripts/b2_lio_map.py)。存档含 10,479 次扫描、662,686 个三维点和 3,876 帧投影，栅格分辨率 0.10 m。

[路径计算](offline_coverage/plant_matrix.py)把未知格和占用格都视作不可通行。以欧氏距离变换筛选净距大于 0.80 m 的自由格，再用八邻域 Dijkstra 计算各区出口到各区入口的路径。对角移动要求两侧正交邻格也可通行。矩阵包含桩和四区共 25 项。C、D 区出入口不同，例如 C→B 为 2.84 m，B→C 为 11.94 m。原 A、B 路线未通过检查，A 改用局部连接绕开窄道，B 改走南侧并保留原表位。[执行前](integration/mission.py)核对距离、端点和区内航点，转场只删除共线冗余格点。

### 2. 动态调度与返程约束

- [遗传算法](offline_ga/scheduler.py)用剩余厂区的排列编码，混合随机、近邻、紧迫度与上轮计划初始化，采用三元锦标赛、顺序交叉、交换变异、精英保留和停滞重启。默认种群 60、65 代、交叉概率 0.8、变异概率 0.1、随机种子 42。
- [解码器](offline_ga/scored.py)先筛选可达且满足返程电量的区域。可执行的紧急事件按分值降序、截止时间升序处理。其余方案按未排任务数、超期数、超期秒数、加权响应时间、路程依次比较。公共道路补巡在四区完成后另行核算，不计入遗传算法的里程目标。
- [事件策略](offline_ga/event_policy.json)中 80 分及以上优先，50–79 分正常排程，低于 50 分先合并同区任务，额外插入需满足最多增加 12 m 转场和 300 s、不耽误既有任务、不额外充电等条件。未分级事件留给人工复核。可在单条事件中指定 `score`。
- [返程模型](offline_ga/dynamic.json)从 88% 开始。派工前要求当前电量高于 25%，扣除转场和区内消耗后仍至少保留 `15 + 1.25 × 0.083 × 回桩距离(m)` 个百分点。区内能耗和服务时长按参考里程缩放，回执更新里程与仿真时间。公共道路补巡另留 10 m 绕行预算，不足时直接返桩。没有电池传感器、实际充电或连续电化学仿真。

### 3. ROS 2 任务发布与局部控制

[联调节点](integration/joint.py)在同一进程中运行调度、执行和审计节点。调度只承诺首项任务，普通事件在执行中入队，收到区域完成回执后重新求解。单轮任务不自动释放下一周期。安全停机事件直接结束运行。在线封路、禁入或电量修正会暂停并交由人工处理，这些状态的自动恢复与多周期充电目前仅在离线版实现。

| 接口 | 数据与用途 |
|---|---|
| `/mission/event` | JSON，包含 `kind`、`zone`、相对秒数 `at`，可选 `score` 和 `within_s` |
| `/mission/task` | JSON，包含序号、区域和航点，每点携带坐标、罐号、方向、仪表号和动作阶段 |
| `/mission/result` | 回传序号、里程、位姿、时间和回桩状态，校验序号与区域后重排 |
| `/coverage/status`、`/coverage/samples` | 分项覆盖率、读表、云台和酸罐采样状态 |
| `/scan`、`/odom` | 雷达点与里程计按时间对齐，供局部绕行和速度保护使用 |

[固定路线控制器](src/b2_gazebo/scripts/ab_patrol.py)根据目标距离和航向误差给出速度，转角大时先转向。[静态绕障](integration/bypass.py)只处理东西宽主路上的小型持续阻塞，至少观察 1.05 s 后试探左右偏移 1.65 m 的路径，并检查栅格和当前扫描净距。[运动预测](src/b2_gazebo/scripts/avoidance.py)用长短时间窗的聚类位移估算横向速度，预测入道时间，按矩形机身扫掠范围缩放速度。[横穿口](integration/crossing.py)增加等待与离场确认。无进展 40 个仿真秒终止任务。

### 4. 覆盖与回桩判定

[相机观测](src/b2_gazebo/scripts/ab_observation.py)和[厂区统计](src/b2_gazebo/scripts/plant_survey.py)将 960×540 RGB、云台关节、里程计按 95 ms 容差匹配。A 区统计地面及上下罐壁，B 区投影七段数码管亮段并要求三帧一致，C、D 区的 13 个定点要求距观测位小于 0.10 m 且全部指定目标连续三帧入镜。道路只统计 470 个中心线样本。回桩目标为 (−5.4, −5.6) m，朝北，校正后保持 2 s。

覆盖率表示预设样本满足视场和几何条件。其余遮挡、真实设备故障、缺陷识别和实机稳定性仍需单独验证。仿真使用平面约束和关节步态，本文结果仅适用于该模型与厂区。
