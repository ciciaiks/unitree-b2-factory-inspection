# b2_gazebo

B2 的 Gazebo11 仿真包：把 `b2_description` 的 URDF 包装成可在 Gazebo 里稳定运行的模型，并提供一个 20m × 14m 的四巡检点车间场景。

## 目录

```
b2_gazebo/
├── urdf/
│   ├── b2_gazebo.urdf.xacro        # .dae 网格版（默认）
│   └── b2_gazebo_simple.urdf.xacro # 纯基本体版（B2_MODEL=simple 时使用）
├── worlds/inspection.world         # 巡检场景：墙、货架、木箱、4 个巡检柜、2 个油桶、3 个动态障碍
├── launch/
│   ├── sim.launch.py               # 仿真 + 模型 + RViz
│   ├── sim_slam.launch.py          # 仿真 + slam_toolbox 建图
│   ├── sim_nav.launch.py           # 仿真 + Nav2（AMCL/Navfn/DWB+RotationShim）
│   └── inspection.launch.py        # 仿真 + Nav2 + 四点巡检（一键演示）
├── config/
│   ├── nav2_params_sim.yaml        # 仿真版 Nav2 参数
│   └── slam_toolbox_sim.yaml       # 仿真版 slam_toolbox 参数
├── maps/inspection_map.*           # 由 world 生成的地图（可直接用于 AMCL）
├── rviz/sim.rviz
├── tools/gen_map_from_world.py     # world -> pgm/yaml 地图生成器
└── scripts/
    ├── bumper_guard.py             # 虚拟保险杠：/cmd_vel -> /cmd_vel_safe
    └── obstacle_driver.py          # 动态障碍：三条路段中点垂直穿越
```

## 运行开关（环境变量）

| 变量 | 取值 | 作用 |
|---|---|---|
| `B2_MODEL` | `mesh`（默认）/ `simple` | 网格模型 / 纯基本体模型 |
| `B2_PHYSICS` | `dynamic`（默认）/ `static` | static 在 Gazebo 11 下推不动模型，仅备份用 |
| `B2_BUMPER` | `on`（默认）/ `off` | off 只关掉"拦截"，节点仍转发指令 |

## 辅助节点

```bash
# 虚拟保险杠（sim.launch 已自动启动）
ros2 run b2_gazebo bumper_guard.py

# 动态障碍：三条路段中点垂直穿越（需要 world 里有 dyn_obs_1..3）
ros2 run b2_gazebo obstacle_driver.py
ros2 run b2_gazebo obstacle_driver.py --ros-args -p speed:=0.5 -p safe_distance:=1.2
```

> 动态障碍物必须是**非 static** 的模型：Gazebo 11 里 static 模型的碰撞体不随 `gz model -x` 更新，
> 激光看不到、代价地图不标记，机器人会直接穿过去。


## 模型做了什么改造

原始 `b2_description.urdf` 是给 `robot_state_publisher` 显示用的：36 个关节全部保留、传感器连杆质量是 `4e-15`、没有任何 `<gazebo>` 标签。直接丢进 Gazebo 会有三个问题：

1. 12 个腿部关节没有控制器 → 模型会瘫在地上；
2. 质量接近 0 的连杆 → Gazebo 报 "inertia is not positive" 并把模型判为无效；
3. 没有碰撞体、没有 `cmd_vel` 接口、没有雷达 → 无法导航。

`b2_gazebo.urdf.xacro` 的处理：

| 处理 | 说明 |
|---|---|
| 腿部关节改 `fixed` | 按站立姿态固化：大腿 0.9 rad、小腿 −1.8 rad，机身中心离地约 0.50 m |
| 删除 rotor/装饰连杆 | 12 个 rotor + head/tail/imu/dc/oc，只保留有网格的连杆 |
| 补碰撞体 | 机身 0.55×0.36×0.22，大小腿和足端用简单几何 |
| `libgazebo_ros_planar_move.so` | 订阅 `/cmd_vel`，发布 `/odom` 和 `odom→base_link`，支持横移（全向） |
| 2D 雷达 | `lidar_link` 上挂 360°/720 线/12m 射线传感器，直接输出 `/scan` |

> 这是"运动学底盘 + 四足外观"方案：不做足端接触力学和步态，换来的是 100% 稳定、极低 CPU。
> 巡检任务验证不需要真步态；后续要做步态（L2/L3），把 fixed 关节改回 revolute 并加
> `gazebo_ros2_control` + `joint_trajectory_controller` 即可。

## 关键话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | 订阅，linear.x / linear.y / angular.z |
| `/odom` | nav_msgs/Odometry | 发布，50 Hz |
| `/scan` | sensor_msgs/LaserScan | 发布，10 Hz，frame = `lidar_link` |
| `/clock` | rosgraph_msgs/Clock | gazebo_ros_init 发布，所有节点需 `use_sim_time:=true` |
| `/tf` | tf2 | `odom→base_link→{hip,thigh,calf,foot,lidar_link}` |

## 地图生成

地图由 world 里的静态碰撞体直接渲染，保证与场景严格一致，分辨率 5 cm：

```bash
ros2 run b2_gazebo gen_map_from_world.py \
  --world $(ros2 pkg prefix b2_gazebo)/share/b2_gazebo/worlds/inspection.world \
  --out-dir $(ros2 pkg prefix b2_gazebo)/share/b2_gazebo/maps \
  --name inspection_map
```

改了 `inspection.world` 的布局后重跑这条命令即可。也可以不用这招，改用 `sim_slam.launch.py` 建图扫一遍再 `map_saver_cli` 保存，两种地图都能给 AMCL 用。

## 常用启动

```bash
ros2 launch b2_gazebo sim.launch.py                    # 只有仿真和模型
ros2 launch b2_gazebo sim_slam.launch.py               # 建图
ros2 launch b2_gazebo sim_nav.launch.py                # 导航
ros2 launch b2_gazebo inspection.launch.py loops:=1    # 一键巡检 1 圈
```

VM 里嫌卡就关掉 gzclient：`gui:=false`。
