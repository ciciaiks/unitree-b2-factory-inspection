# 宇树 B2 工厂室外巡检仿真（ROS 2 Humble + Gazebo 11）

在 Gazebo 中重建铜冶炼厂室外厂区，基于 Unitree B2 平台实现：

- **运动学小跑步态**：`trot_ik.py` 100 Hz，支撑期 x/y 二维世界坐标锚定，端点连续；
- **FAST-LIO2 建图**：16 线 3D 雷达 + 200 Hz IMU，在线生成 2D 栅格和累计 3D 点云；
- **Nav2 自主巡检**：先验地图 + AMCL + NavFn + DWB，`b2_patrol` 自动巡检四个厂区点位；
- **完整工具链**：场景/地图生成、离线 2D/3D 查看器、步态验证脚本。

![系统架构](docs/images/system_architecture.png)

> 详细的架构、文件功能和“初始文件 vs 我们的新增/优化”见
> [docs/系统架构与文件说明.md](docs/系统架构与文件说明.md)。

---

## 一、最终交付一览

| 项 | 内容 |
|---|---|
| 机器人 | Unitree B2（`b2_description` 官方网格，`b2_gazebo_walk*.urdf.xacro` 仿真模型） |
| 仿真 | Gazebo 11 classic |
| 步态 | `trot_ik`（trot，duty 0.50，100 Hz，支撑期 x/y 世界锚定；运动学底盘） |
| 建图 | FAST-LIO2 + `b2_lio_adapter` + `b2_lio_map`（raw3d）+ `b2_lio_cloud_accum` |
| 导航 | Nav2（AMCL + NavFn + DWB）+ `b2_patrol` 四点巡检 |
| 场景 | 60 m × 44 m 铜冶炼厂室外厂区（166+ 模型，脚本生成） |
| 最终包 | `b2_gazebo`、`b2_description`、`b2_patrol`、`FAST_LIO_ROS2`、`livox_ros_driver2` |

### 主要特性

- **步态**：对角小跑；摆动 x/y 三次 Hermite + 五点抬腿样条；支撑期世界坐标锚定；
  摆动终点 = 下一段支撑起点，支撑终点 = 摆动起点；`/joint_states` 100 Hz 驱动相位；
  `/odom` 用 twist 外推；默认关闭会扰动目标的 FK 反馈。
- **建图**：FAST-LIO2 位姿 + 完整 3D 点云投影成 2D（高度带 0.25–1.5 m），带内射线标空闲，
  保存/显示时裁外圈并合并被围住的未知；3D 点云按 0.1 m 体素累计。
- **巡检**：四个点位在厂区内部设施跟前；Nav2 自动导航、到点环视 360°、CSV 日志；AMCL 针对大场地调参。
- **场景**：酸罐区、总降压变电站、制氧站、管廊、泵房、道路、围墙大门、灯柱/消火栓；
  `world`/`map` 都由脚本生成。
- **工具**：离线 `docs/lio_viewer/map_viewer.html` 可看 2D 栅格 + 3D 点云，无需 ROS。

---

## 二、最终目录

```
src/
├── b2_gazebo/                     # 仿真、步态、建图核心包
│   ├── launch/
│   │   ├── sim.launch.py          # 仿真核心（仅 walkik / walklio）
│   │   ├── sim_walkik.launch.py   # 场景 + walkik 步态（手动/遥控）
│   │   ├── sim_nav.launch.py      # 仿真 + Nav2
│   │   ├── inspection.launch.py   # 仿真 + Nav2 + 巡检
│   │   ├── inspection_walkik.launch.py  # 一键巡检（walkik）
│   │   └── sim_lio.launch.py      # walklio + FAST-LIO2 建图
│   ├── scripts/
│   │   ├── trot_ik.py             # 步态节点（IK + 世界锚定）
│   │   ├── b2_lio_adapter.py      # 3D 点云/IMU 适配 + /scan
│   │   ├── b2_lio_map.py          # FAST-LIO 位姿 → 2D 栅格
│   │   ├── b2_lio_cloud_accum.py  # 3D 体素累计
│   │   ├── map_tour.py            # 自动巡游
│   │   └── bumper_guard.py        # 虚拟保险杠
│   ├── src/planar_stabilizer.cpp  # 水平/高度稳定插件
│   ├── config/                    # fastlio、Nav2、ros2_control
│   ├── urdf/                      # b2_gazebo_walk / walk_lio
│   ├── worlds/factory.world       # 工厂场景
│   ├── maps/                      # factory_map.* / factory_map_lio.*
│   ├── rviz/                      # sim.rviz / lio.rviz
│   └── tools/                     # 场景/地图/查看器/步态验证工具
├── b2_description/                # 官方 B2 URDF + 网格（保留原模型资产）
├── b2_patrol/                     # 四点巡检节点 + waypoints.yaml
├── FAST_LIO_ROS2/                 # FAST-LIO2（上游，适配构建）
└── livox_ros_driver2/             # 仅消息接口（CustomMsg/CustomPoint）
docs/
├── 系统架构与文件说明.md           # 架构图、与原工程的对比、逐文件说明
├── 步态仿真实现记录.md             # 25 节步态调试记录
├── FAST-LIO2仿真建图说明.md        # 建图链路、参数、保存与限制
├── 两种建图方案对照.md             # 旧 2D 基线 vs FAST-LIO、保留位置
├── 工厂场景建模说明.md             # 场景布局与生成方法
├── images/                        # 架构图、地图对比图
└── lio_viewer/map_viewer.html     # 离线 2D/3D 查看器
```

旧版本（实机驱动、旧 slam/nav、实验模型/步态、2D slam_toolbox 基线和 v2 可选后端）已从主分支清理，
保留在 git 标签 `slam-toolbox-baseline`、`fastlio-v1`、`fastlio2-mapping-v3` 与本地 `backups/` 中。

---

## 三、环境依赖

Ubuntu 22.04、ROS 2 Humble、Gazebo 11 classic：

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-navigation2 ros-humble-nav2-bringup \
    ros-humble-xacro ros-humble-robot-state-publisher \
    ros-humble-tf2-tools \
    python3-colcon-common-extensions python3-yaml
```

`FAST_LIO_ROS2` 的 C++ 依赖（PCL、Eigen 等）按上游要求安装。

---

## 四、编译

```bash
mkdir -p ~/b2_ws/src
cd ~/b2_ws/src
git clone <本仓库地址> b2-factory-inspection
# 把仓库中的 src/* 放到 ~/b2_ws/src/ 下（保持 b2_gazebo 等包名）

cd ~/b2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

> 仿真只需要 `b2_gazebo`、`b2_patrol`、`b2_description`；建图还需要 `fast_lio` 和 `livox_ros_driver2`。
> `FAST_LIO_ROS2` 仅编译消息接口的 `livox_ros_driver2` 已保留，无需真实 Livox 硬件。

---

## 五、快速开始

### 1. 只看场景 + 步态

```bash
ros2 launch b2_gazebo sim_walkik.launch.py
# 另一终端：键盘控制（i 前进，k 停）
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3
```

无界面：`gui:=false use_rviz:=false`。

### 2. 一键巡检（仿真 + 步态 + Nav2 + 四点巡检）

```bash
ros2 launch b2_gazebo inspection_walkik.launch.py
ros2 launch b2_gazebo inspection_walkik.launch.py gui:=false use_rviz:=false
```

四个巡检点：酸罐区 (-19.0, 8.6)、变电站 (18.0, 8.8)、制氧站 (15.5, -12.0)、泵房管廊 (-12.5, -5.6)。

### 3. FAST-LIO2 自动建图

```bash
ros2 launch b2_gazebo sim_lio.launch.py                # 自动巡游，约 9 分钟
ros2 service call /save_lio_map std_srvs/srv/Trigger {}  # 保存 2D 地图
ros2 service call /save_lio_pcd std_srvs/srv/Trigger {}  # 保存 3D 点云
```

默认保存到 `~/b2_ws/maps/factory_map_lio.pgm|yaml` 和 `factory_map_lio_3d.pcd`；
仓库内也带有一份已保存结果（`src/b2_gazebo/maps/`）。

查看结果：`docs/lio_viewer/map_viewer.html`（浏览器直接打开）或 RViz `rviz/lio.rviz`。

> 手动建图：`sim_lio.launch.py tour:=false`，再用键盘遥控。
> 旧 2D slam_toolbox 基线在 tag `slam-toolbox-baseline`，不参与当前主分支链路。

### 4. 修改场景或重新生成先验地图

```bash
cd src/b2_gazebo/tools
python3 gen_factory_world.py --out ../worlds/factory.world
python3 gen_map_from_world.py --world ../worlds/factory.world \
    --out-dir ../maps --name factory_map \
    --resolution 0.05 --room -30 30 -22 22 --margin 1.5
```

`gen_map_from_world.py` 的 `--max-height 1.5` 会忽略高于 1.5 m 的架空管道，避免堵住地面通道。

### 5. 清理残留进程

```bash
bash src/b2_gazebo/tools/clean_all.sh
```

---

## 六、关键参数

### 步态（`sim.launch.py` walkik/walklio 分支）

```python
gait_pattern  = 'trot'
duty          = 0.50
max_step      = 0.20        # 0.3 m/s 时步频约 0.75 Hz
step_lift     = 0.04
stand_z       = -0.50
baked_stance  = False
world_anchor  = True        # 支撑期 x/y 二维世界锚定
fk_feedback   = False       # 默认关闭
```

### FAST-LIO（`config/fastlio_b2sim.yaml`）

`scan_line=16`、`point_filter_num=1`、`filter_size_surf/map=0.25`、`max_iteration=4`；
`2D` 高度带世界 `0.25–1.5 m`，`raw3d` 模式；参数见建图说明文档。

### Nav2/AMCL（`config/nav2_params_sim.yaml`）

alpha 0.002、recovery 关闭、update_min 0.25；先验地图 `factory_map`。

---

## 七、实测结果

- **巡检**（`inspection_walkik`，无界面）：第 1 圈 4/4 全部成功；单点耗时约 66–102 s。
- **步态**（0.3 m/s 直行）：支撑期目标世界坐标漂移 0；实际足端残余约 3–6 mm（0.65 s 支撑）。
- **转向**（0.6 rad/s）：目标 x/y 漂移 0；TF 实测残余约 0.4–1.2 cm。
- **FAST-LIO**（176 m 巡游）：末端位置漂移约 0.2 m；最终 2D 地图 615×453、占用 19,931 像素、
  未知 33,051（约 11.9%，真实盲区）；到真值障碍距离中位数 0.00 m、p90 0.10 m。
- 2D 地图对比见 `docs/images/lio_map_2d_compare.png`（左：初版；右：最终清理）。

---

## 八、已知限制

1. 底盘仍是 `planar_move` 恒速推进，**没有真实足地推进力**；步态是运动学/视觉步态；
2. 关节位置控制带宽使支撑脚仍有约 3–6 mm 残余（0.3 m/s），不是绝对零滑移；
3. 机身没有人为起伏（稳定器固定高度）；
4. AMCL 在长时间运行后偶尔漂移，可能造成单点失败；
5. 巡检导航使用先验地图；FAST-LIO 地图需要人工保存/选用后才能给 Nav2 使用；
6. FAST-LIO2 没有回环闭合，多圈后会有累积漂移（仿真 IMU 为理想数据）；
7. 16 线 × 360 束 × 10 Hz 的 3D 雷达在 VM 里实际约 8.5 Hz，CPU 负载较高。

---

## 九、文档

- [系统架构与文件说明](docs/系统架构与文件说明.md)：架构图、初始文件对比、逐文件功能
- [步态仿真实现记录](docs/步态仿真实现记录.md)：25 节步态调试过程
- [FAST-LIO2仿真建图说明](docs/FAST-LIO2仿真建图说明.md)：建图链路、参数和限制
- [两种建图方案对照](docs/两种建图方案对照.md)：旧 2D 基线与 FAST-LIO 的对比、版本保留
- [工厂场景建模说明](docs/工厂场景建模说明.md)：场景布局、生成脚本、AMCL 调参

---

## 十、参考与致谢

- Unitree B2 官方 URDF / 网格（`b2_description`）；
- 步态规划参考：MIT Mini Cheetah 步态规划（相位分配与五点关键点抬高曲线）；
- 场景定位参考：《面向工厂巡检的机器人任务调度与行进控制算法设计》（铜冶炼厂布局与任务要求）；
- FAST-LIO2：Ericsii/FAST_LIO_ROS2（ROS 2 分支，已做构建适配）。

## 许可

ROS 2 包按 `package.xml` 使用 BSD-3-Clause；`b2_description` 的模型与网格版权归 Unitree 所有。
