# 宇树 B2 工厂室外巡检仿真（ROS 2 Humble + Gazebo 11）

基于宇树 Unitree B2 四足机器人平台的**工厂室外巡检仿真系统**：在 Gazebo 中重建铜冶炼厂厂区
（酸罐区、总降压变电站、制氧站、管廊、泵房），实现了 B2 的小跑步态、Nav2 自主导航与
四点自动巡检，并对步态做了从"轨迹规划"到"足端世界坐标锚定"的完整调试。

<p align="center">
  <img src="src/b2_gazebo/maps/factory_map_preview.png" width="640" alt="factory map">
</p>

---

## 一、项目简介

| 项 | 说明 |
|---|---|
| 机器人 | Unitree B2（官方网格模型，74.58 kg） |
| 仿真引擎 | Gazebo 11（classic） |
| 中间件 | ROS 2 Humble |
| 导航 | Nav2（AMCL + NavFn + DWB） |
| 巡检 | `b2_patrol`：按点位循环导航 → 到点环视 360° → 记录 CSV 日志 |
| 场景 | 60 m × 44 m 室外厂区，166+ 个静态模型 |
| 步态 | 对角小跑（trot），运动学驱动 + 支撑期 x/y 二维世界坐标锚定 |

### 主要特性

- **工厂室外场景**：酸罐区（4 台立式储罐 + 围堰 + 泵组 + 进出管）、总降压变电站（2 台主变 + 控制楼 + 围栏）、
  制氧站、管廊（立柱 + 架空管道）、泵房、烟囱/水塔地标、道路标线、围墙大门、灯柱消火栓。
  场景与 2D 地图都由脚本生成（`gen_factory_world.py` / `gen_map_from_world.py`）。
- **厂区内部巡检**：巡检点位于围堰 / 围栏**内部**、设备跟前，机器狗从道路开到门口进入厂区后拍照；
  围堰和围栏南侧都留了 3–4 m 开口。
- **B2 步态**：摆动相用「三点 Hermite（起落点速度为零）+ 五点关键点样条（抬腿曲线）」，
  支撑相用 **x/y 二维世界坐标锚定**；摆动终点 = 下一段支撑起点、支撑终点 = 摆动起点，
  `/joint_states` 100 Hz 驱动相位，`/odom` 位姿用 twist 外推，默认关闭会扰动目标的 FK 反馈。
- **转弯侧向步**：除前后步幅外加入 `dy = wz·hip_x·T` 的侧向步（髋外摆实现，支撑期 y 也锚定），机身保持水平。
- **暂停/恢复连续**：暂停后保持相位与姿态；恢复时支撑腿按实测足端重新锚定，而不是沿用旧锚点。
- **AMCL 适配大场地**：alpha 0.2→0.02（最终 0.002），关闭 recovery，增加不对称地标。
- **完整调试工具**：`tools/` 下有足端世界坐标追踪、支撑期静止性统计、周期估计、几何标定等脚本。

---

## 二、系统架构

```
 ┌──────────────────────────── 巡检任务层 ────────────────────────────┐
 │  b2_patrol (patrol_node)  按 waypoints.yaml 循环下发 NavigateToPose    │
 │    └─ 到点环视 360°（/cmd_vel）→ 写 CSV 日志                           │
 └───────────────┬────────────────────────────────────────────────────┘
                 │ NavigateToPose
 ┌───────────────▼──────────── 导航层（Nav2）──────────────────────────┐
 │  bt_navigator / planner(NavFn) / controller(DWB) / amcl / map_server  │
 │  map: factory_map.pgm (63 m × 47 m, 0.05 m/px)                       │
 └───────────────┬────────────────────────────────────────────────────┘
                 │ /cmd_vel
 ┌───────────────▼──────────── 仿真层（Gazebo 11）─────────────────────┐
 │  factory.world ── 酸罐区 / 变电站 / 制氧站 / 管廊 / 泵房 / 道路 / 标识  │
 │  b2_gazebo_walk.urdf.xacro                                         │
 │    ├─ planar_move（/cmd_vel_safe → 机身位姿 + odom/TF）              │
 │    ├─ b2_planar_stabilizer（只做 roll/pitch 水平，kinematic_level）    │
 │    ├─ gazebo_ros2_control（12 关节位置控制）                          │
 │    └─ 官方 B2 网格 + 2D 激光雷达                                       │
 │  trot_ik.py（100 Hz）：相位 → 足端目标 → IK → /forward_position_controller/commands │
 └─────────────────────────────────────────────────────────────────────┘
```

### 步态（`trot_ik.py`）关键实现

| 环节 | 做法 |
|---|---|
| 相位/步态 | 小跑，`duty=0.50`，相位偏移 FL 0、RR 0、FR 0.5、RL 0.5 |
| 步幅自适应 | `f = duty·v/max_step`，保证步幅恒为 `max_step`（0.3 m/s → 0.75 Hz） |
| 更新频率 | 每个 `/joint_states`（100 Hz）回调推进相位（用消息仿真时间戳）；`/odom` 20 Hz 用 twist 外推到当前时刻 |
| 摆动相轨迹 | x/y：三次 Hermite（两端速度 0）；z：五点关键点 Catmull-Rom 样条，抬腿 0.04 m |
| 支撑相 | **x/y 世界坐标锚定**（锚点由摆动的最后一个目标点给出，支撑期反解回机身系）；默认关闭 FK 反馈 |
| 关节角约定 | URDF 小腿角是相对大腿的：`q_calf = a2 − a1`（`baked_stance=False`） |
| 转弯 | 侧向步 `dy = −wz·x`、前后步幅 `dx = (v + wz·y)·T`，换算成髋外摆；支撑期 y 也按世界锚点反解 |
| 暂停/恢复 | 保持相位、锚点与当前姿态；恢复时支撑腿按实测足端重新锚定 |
| 姿态稳定 | 稳定器 `kinematic_level=true`、`sway_gain=0`（不做重心摆动，只摆正 roll/pitch） |

---

## 三、目录结构

```
src/
├── b2_gazebo/                # 仿真包（核心工作）
│   ├── worlds/factory.world  # 工厂室外场景（脚本生成）
│   ├── maps/factory_map.*    # 2D 地图（脚本生成）
│   ├── urdf/                 # b2_gazebo_walk.urdf.xacro 等
│   ├── launch/
│   │   ├── sim_lio.launch.py           # 场景 + 3D 雷达/IMU + FAST-LIO2 + 建图
│   │   ├── sim_walkik.launch.py        # 场景 + B2 网格 + 小跑 IK 步态
│   │   ├── inspection_walkik.launch.py # 场景 + 步态 + Nav2 + 四点巡检
│   │   ├── sim.launch.py / sim_nav.launch.py / inspection.launch.py
│   │   └── sim_slam.launch.py / sim_go2.launch.py / sim_physical.launch.py ...
│   ├── scripts/trot_ik.py    # 步态节点（相位/轨迹/IK/世界锚定）
│   ├── scripts/b2_lio_adapter.py # 3D 雷达/IMU 适配（补 time/ring，生成 /scan）
│   ├── scripts/b2_lio_map.py     # LIO 位姿 + /scan → 2D 占用栅格
│   ├── scripts/map_tour.py       # 自动巡游建图
│   ├── src/                  # planar_stabilizer、joint_pd 等 C++ 插件
│   ├── config/               # Nav2、ros2_control、slam 参数
│   └── tools/                # 场景/地图生成器 + 步态测量工具
├── b2_patrol/                # 四点巡检节点 + waypoints.yaml
├── b2_description/           # 官方 B2 URDF 与网格（含 .dae，约 162 MB）
├── FAST_LIO_ROS2/            # FAST-LIO2（Ericsii/FAST_LIO_ROS2，branch ros2）
├── livox_ros_driver2/        # 仅消息接口（CustomMsg/CustomPoint，编译 FAST-LIO 用）
├── b2_slam/                  # 实机建图（slam_toolbox）
├── b2_navigation/            # 实机导航配置
├── b2_driver/ b2_twist_bridge/ ...  # 实机驱动、速度桥接、键盘控制
└── maps/                     # 实机地图

docs/
├── 步态仿真实现记录.md        # 步态调试全过程（25 节，含每次实测数据）
├── 工厂场景建模说明.md        # 场景/地图生成方法与布局
├── 仿真巡检操作手册.md        # 仿真巡检完整步骤与排错
└── 仿真学习记录.md
```

---

## 四、环境依赖

- Ubuntu 22.04、ROS 2 Humble、Gazebo 11（classic）
- 依赖包：

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-navigation2 ros-humble-nav2-bringup \
    ros-humble-slam-toolbox ros-humble-xacro ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher ros-humble-tf2-tools \
    python3-colcon-common-extensions python3-yaml
```

---

## 五、快速开始

```bash
mkdir -p ~/b2_ws/src && cd ~/b2_ws/src
git clone <本仓库地址> unitree-b2-factory-inspection
cd ~/b2_ws
colcon build --packages-select b2_gazebo b2_patrol   # 实机驱动包可跳过
source install/setup.bash
```

### 1. 只看场景 + 步态

```bash
ros2 launch b2_gazebo sim_walkik.launch.py
# 键盘遥控（speed 建议 0.3）
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3
```

### 2. 一键巡检（场景 + 步态 + Nav2 + 四点巡检）

```bash
ros2 launch b2_gazebo inspection_walkik.launch.py
ros2 launch b2_gazebo inspection_walkik.launch.py gui:=false use_rviz:=false  # 无界面
```

四个巡检点（均在厂区内部）：

| 点位 | 坐标 (x, y) | 朝向 | 位置 |
|---|---|---|---|
| A 酸罐区 | (-19.0, 8.6) | 东北 | 围堰内、储罐之间 |
| B 变电站 | (18.0, 8.8) | 北 | 围栏内、主变前 |
| C 制氧站 | (15.5, -12.0) | 东 | 厂房与储罐之间 |
| D 泵房管廊 | (-12.5, -5.6) | 南偏东 | 泵房前、泵组跟前 |

### 3. FAST-LIO2 建图（自己建图，不用先验地图）

```bash
ros2 launch b2_gazebo sim_lio.launch.py                # 自动巡游建图（约 9 分钟）
ros2 service call /save_lio_map std_srvs/srv/Trigger {}  # 保存 -> ~/b2_ws/maps/factory_map_lio.pgm/yaml
```

详见 [FAST-LIO2仿真建图说明](docs/FAST-LIO2仿真建图说明.md)。

> RViz 会自动用 `rviz/lio.rviz` 打开：**左侧 2D 栅格 `/lio_map` + 右侧累计 3D 点云 `/b2/lio/map_accum`**
>（`/cloud_registered` 只是单帧，直接看会很稀；累计节点按 0.10 m 体素去重，每秒发布一次）。
> 保存后的地图（`maps/factory_map_lio.*`、`factory_map_lio_3d.pcd`）可双击
> [`docs/lio_viewer/map_viewer.html`](docs/lio_viewer/map_viewer.html) 离线查看（2D 栅格 + 3D 点云）。
>
> **2D 地图（v3，默认）**：`b2_lio_map` 的 `raw3d` 模式用 FAST-LIO 位姿 + **完整 3D 点云投影**
>（世界 0.25–1.5 m 高度带内所有点标占用，带内射线标空闲；保存/显示时裁外圈并合并被围住的未知）。
> 实测 176 m 巡游末端 LIO 仅漂 ~0.2 m，2D 重影基本消除：占用 31,215→**19,931**、未知 **33,051**（11.9%，
> 剩余为未观测盲区）、到真值障碍距离中位数 0.70 m→**0.00 m**。
> slam_toolbox 2D 后端仍保留（`slam_backend:=true`），但实测其 2D 扫描匹配会让位姿引入
> ~0.85 m / 3.66° 误差，所以**默认关闭**。

> 旧方案（slam_toolbox 2D，`sim_slam.launch.py`）与新的 FAST-LIO2 方案**分别保存、互不覆盖**：
> 本地快照在 `backups/SLAM_TOOLBOX_BASELINE_20261216/`、`backups/FASTLIO_V1_20261216/`（及同名 zip），
> git 标签为 `slam-toolbox-baseline`、`fastlio-v1`，对照见 [两种建图方案对照](docs/两种建图方案对照.md)。

### 4. 修改场景布局

```bash
cd src/b2_gazebo/tools
python3 gen_factory_world.py --out ../worlds/factory.world
python3 gen_map_from_world.py --world ../worlds/factory.world \
    --out-dir ../maps --name factory_map \
    --resolution 0.05 --room -30 30 -22 22 --margin 1.5
```

`gen_map_from_world.py` 支持 `--max-height 1.5`：高于 1.5 m 的碰撞体（架空管道、管廊横梁）
不会写入 2D 地图，避免挡住地面通行。

### 5. 清理残留进程

```bash
bash src/b2_gazebo/tools/clean_all.sh
```

仿真/Nav2 残留的同名节点会导致 `失败: 目标被拒绝` 与 `Failed to change state for node: map_server`。

---

## 六、关键参数

### 步态（`sim.launch.py` → walkik 分支）

```python
gait_pattern  = 'trot'       # 对角小跑
duty          = 0.50
max_step      = 0.20 m       # 0.3 m/s 时步频 0.75 Hz
step_lift     = 0.04 m
stand_z       = -0.50        # 膝关节内角约 91°
baked_stance  = False        # 小腿角 = 相对大腿（关节角约定）
world_anchor  = True         # 支撑期 x/y 二维世界坐标锚定
fk_feedback   = False        # 默认关闭；开启会用实测误差改写支撑目标
prep_time     = 0.05 s
direction     = 1.0
```

出生高度 `z = 0.505`（`stand_z 0.50 + 贴地 5 mm`，髋关节无 z 偏移）。

### AMCL（`config/nav2_params_sim.yaml`）

| 参数 | 值 | 说明 |
|---|---|---|
| alpha1–5 | 0.002 | 仿真里程计无打滑，应信任 odom |
| recovery_alpha_fast/slow | 0 / 0 | 关闭粒子恢复，避免大场地跳变 |
| update_min_d / a | 0.25 / 0.25 | 降低更新抖动 |

### 巡检（`inspection.launch.py`）

启动延迟 32 s、`startup_delay` 30 s、`max_retries` 8 次（大场地 Nav2 激活更慢）。

---

## 七、实测数据

### 场景巡检（无界面，`inspection_walkik.launch.py`）

```
第 1 圈：A_酸罐区 67.2 s ✓  B_变电站 101.9 s ✓  C_制氧站 66.3 s ✓  D_泵房管廊 86.2 s ✓
```

### 步态（机身静止、顶住货架原地迈步）

```
足端世界 x 恒为 2.138 (±0.001 m)，z 0.005→0.045→0.005 平滑
```

### 步态（0.3 m/s 直行）

```
机身速度   0.300 m/s（与指令一致）
步频       0.74 Hz（1.345 s 周期）
抬腿       0.039 m（指令 0.04）
支撑期     足端世界 x 漂移 ~3–6 mm / 0.65 s（目标 0；由关节跟踪带宽决定）
姿态       roll/pitch = 0.000，z 恒定 0.505
```

---

## 八、已知限制

1. 机身由 `planar_move` 恒速推进，**没有真实足地推进力**，是运动学步态；
2. 行进中支撑脚仍有 1–2 cm 残余滑移；
3. 机身无人为起伏（稳定器固定高度）；
4. AMCL 长时间运行后偶发漂移（约 1–2 圈后可能出现单点失败）；
5. 大面积厂区依赖先验地图（`factory_map`），不是在线 SLAM；
6. FAST-LIO2 没有回环闭合，多圈后会有累积漂移（仿真 IMU 为理想数据）；
7. 3D 雷达（16 线 × 360 束 × 10 Hz）在 VM 里实际约 8.5 Hz，CPU 负载较高。

---

## 九、文档

- [步态仿真实现记录](docs/步态仿真实现记录.md)：两条路线（力驱动 / 运动学）的完整调试过程、23 次迭代、每次实测数据与结论
- [FAST-LIO2仿真建图说明](docs/FAST-LIO2仿真建图说明.md)：3D 雷达/IMU 接入、FAST-LIO2 配置、2D 投影与限制
- [两种建图方案对照](docs/两种建图方案对照.md)：slam_toolbox 2D 与 FAST-LIO2 的保存位置、git 标签与运行入口
- [工厂场景建模说明](docs/工厂场景建模说明.md)：场景布局、生成脚本、AMCL 调参原因
- [仿真巡检操作手册](docs/仿真巡检操作手册.md)：完整步骤、验收标准与排错

---

## 十、参考与致谢

- Unitree B2 官方 URDF / 网格（`b2_description`）；
- 步态规划参考：MIT Mini Cheetah 步态规划（相位分配与五点关键点抬高曲线）；
- 场景定位参考：《面向工厂巡检的机器人任务调度与行进控制算法设计》（铜冶炼厂：酸罐区 / 变电站 / 制氧站）。

## 许可

ROS 2 包按 `package.xml` 使用 BSD-3-Clause；`b2_description` 的模型与网格版权归 Unitree 所有。
