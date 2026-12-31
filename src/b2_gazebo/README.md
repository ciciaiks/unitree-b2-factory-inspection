# b2_gazebo

新版[全厂动态巡检与实测结果](../../README.md)使用仓库根目录的 [运行脚本](../../integration/run.sh)。用 `B2_CASE=plant` 或 `B2_CASE=scored` 选择多周期实验，默认保留单轮道路补巡。详见[运行与数据复核](../../docs/study/README.md)。下方保留各独立演示入口。

B2 工厂巡检仿真的核心包：Gazebo 场景、walkik/walklio 模型、步态、FAST-LIO 适配、2D/3D 地图节点和工具。

完整架构和逐文件说明见仓库根目录的
[`docs/系统架构与文件说明.md`](../../docs/系统架构与文件说明.md)。

## 启动入口

| 命令 | 作用 |
|---|---|
| `ros2 launch b2_gazebo sim_walkik.launch.py` | 场景 + walkik 步态（键盘或 `/cmd_vel` 控制） |
| `ros2 launch b2_gazebo sim_nav.launch.py` | 场景 + Nav2（AMCL/NavFn/DWB） |
| `ros2 launch b2_gazebo inspection_walkik.launch.py` | 场景 + walkik + Nav2 + `b2_patrol` 四点巡检 |
| `ros2 launch b2_gazebo sim_lio.launch.py` | walklio + FAST-LIO2 自动巡游建图 |

`sim.launch.py` 支持的环境变量/参数：

- `B2_MODEL=walkik`（默认，2D 雷达 + 步态）或 `walklio`（16 线 3D 雷达 + IMU + 步态）；
- `gui:=false`、`use_rviz:=false` 减少 VM 负担；
- `B2_BUMPER=off` 只关闭虚拟保险杠拦截，节点仍转发 `/cmd_vel_safe`。

## 文件

```
b2_gazebo/
├── launch/     sim.launch.py、sim_walkik、sim_nav、inspection、inspection_walkik、sim_lio
├── scripts/    trot_ik.py、b2_lio_adapter/map/cloud_accum、map_tour、bumper_guard
├── src/        planar_stabilizer.cpp（Gazebo 水平/高度稳定插件）
├── config/     fastlio_b2sim.yaml、nav2_params_sim.yaml、ros2_control_walk.yaml
├── urdf/       b2_gazebo_walk.urdf.xacro、b2_gazebo_walk_lio.urdf.xacro
├── worlds/     factory.world
├── maps/       factory_map.*（先验地图）、factory_map_lio.*（FAST-LIO 地图）
├── rviz/       sim.rviz、lio.rviz
└── tools/      gen_factory_world、gen_map_from_world、make_map_viewer、clean_all、feet4、trace_fl
```

## 主要接口

- 底盘/步态：`/cmd_vel` → `bumper_guard` → `/cmd_vel_safe` → `planar_move`；`trot_ik` 读 `/cmd_vel`、`/odom`、`/joint_states`，输出 12 关节目标。
- 建图：`/b2/lio/points`、`/b2/lio/imu` → FAST-LIO → `/Odometry`、`/cloud_registered` → `/lio_map`、`/b2/lio/map_accum`。
- 保存：`/save_lio_map`、`/save_lio_pcd`（`std_srvs/Trigger`）。
- 地图：`maps/factory_map.pgm/yaml` 给 Nav2/AMCL；`maps/factory_map_lio.*` 是 FAST-LIO 输出。

构建：

```bash
cd ~/b2_ws && colcon build --packages-select b2_description b2_gazebo b2_patrol
source install/setup.bash
```

> 完整系统（含 FAST-LIO2）请按根目录 README 构建整个工作区。
