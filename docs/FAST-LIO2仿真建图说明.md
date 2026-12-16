# FAST-LIO2 仿真建图说明

把实机上用的 FAST-LIO2（激光-惯性里程计）搬到 Gazebo 仿真里，让机器狗自己建图，
而不是用脚本生成的先验地图。

## 链路

```
walklio 模型（b2_gazebo_walk_lio.urdf.xacro）
   ├── 16 线 3D 雷达  → /b2/lio/points_raw  (PointCloud2, lidar_link)
   └── 200 Hz IMU     → /b2/lio/imu_raw     (sensor_msgs/Imu, imu_link)
        ↓  b2_lio_adapter（补 intensity / time / ring，同时压成 /scan）
   ├── /b2/lio/points  (velodyne 风格 PointCloud2，给 FAST-LIO2)
   ├── /b2/lio/imu
   └── /scan           (2D 激光，高度带 -0.25 ~ +0.35 m)
        ↓  FAST-LIO2（fast_lio / fastlio_mapping）
   ├── /Odometry            (camera_init -> body)
   └── /cloud_registered    (camera_init 系点云)
        ↓  b2_lio_map（按 LIO 位姿把 /scan 投成 2D 栅格）
   └── /lio_map  (nav_msgs/OccupancyGrid)  服务 /save_lio_map -> PGM + YAML
```

## 文件

| 文件 | 作用 |
|---|---|
| `urdf/b2_gazebo_walk_lio.urdf.xacro` | B2 模型 + 16 线 3D 雷达 + 200 Hz IMU |
| `scripts/b2_lio_adapter.py` | 点云/IMU 适配：补 `intensity/time/ring`，生成 `/scan` |
| `scripts/b2_lio_map.py` | 2D 占用栅格：`/scan` + LIO 位姿做射线投射；服务保存地图 |
| `scripts/map_tour.py` | 自动巡游（沿 N-S 路、东西主干道走一圈） |
| `config/fastlio_b2sim.yaml` | FAST-LIO2 参数（lidar_type 2、 extrinsic_T 等） |
| `launch/sim_lio.launch.py` | 一键启动：场景 + 步态 + 传感器 + 适配器 + FAST-LIO + 建图 |
| `src/FAST_LIO_ROS2/` | 上游 [Ericsii/FAST_LIO_ROS2](https://github.com/Ericsii/FAST_LIO_ROS2)（branch `ros2`） |
| `src/livox_ros_driver2/` | 仅消息接口（CustomMsg / CustomPoint），FAST-LIO 编译用 |

## 使用

```bash
# 1. 一键开始（自动巡游建图）
ros2 launch b2_gazebo sim_lio.launch.py
#   无界面：
ros2 launch b2_gazebo sim_lio.launch.py gui:=false use_rviz:=false

# 2. 等巡游结束，保存地图（生成 ~/b2_ws/maps/factory_map_lio.pgm + .yaml）
ros2 service call /save_lio_map std_srvs/srv/Trigger "{}"

# 只想手动开车建图：
ros2 launch b2_gazebo sim_lio.launch.py tour:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3
```

> 启动前建议先清残留进程：`bash src/b2_gazebo/tools/clean_all.sh`。

## 关键参数（`config/fastlio_b2sim.yaml`）

```yaml
preprocess.lidar_type: 2          # Velodyne 风格 PointCloud2
preprocess.scan_line: 16
preprocess.timestamp_unit: 2      # 微秒
filter_size_surf: 0.3
filter_size_map: 0.3
max_iteration: 3
mapping.extrinsic_T: [0.34218, 0, 0.17851]   # 雷达在 IMU（base_link）系下的位置
mapping.extrinsic_R: 单位阵
mapping.extrinsic_est_en: false
```

## 适配器要点

1. **补字段**：FAST-LIO 的 velodyne 分支按 `x,y,z,intensity,time,ring` 读点，
   Gazebo 的 3D 雷达只有 `x,y,z`（可能带 intensity）。适配器按垂直角
   `ring = round((atan2(z, r) + 0.2618) / 0.5236 * 15)` 补 `ring`。
2. **逐点时间**：仿真的一帧雷达是"瞬时快照"（没有扫描过程），所以 `time` 全置 0；
   仅最后一点置 1e-6 以触发 FAST-LIO 的 `given_offset_time` 分支（避免它用 yaw 反推逐点时间）。
   代价是**不做运动畸变补偿**——在 0.3 m/s 下每帧点的位移 < 3 cm，可以接受。
3. **2D 激光**：同一份 3D 点云按高度带 `-0.25 ~ +0.35 m` 压成 720 束 LaserScan，
   既给建图节点用，也能给 Nav2 / slam_toolbox 用。

## 已知限制

- FAST-LIO2 本身**没有回环闭合**：长距离回到起点不会自动校正，大场地多圈会有累积漂移；
- 仿真的 IMU 是理想数据（无噪声、无零偏），所以配准精度看起来会比实机好；
- 16 线 × 360 束 × 10 Hz 的 CPU 射线渲染会占用较多资源，`/b2/lio/points` 实测约 8.5 Hz；
- 2D 地图是 `/scan` 射线投射的产物，不含 3D 高度信息（3D 点云在 `/cloud_registered`）。

## 实测结果（2026-12-16，VM 4 核，无界面）

自动巡游路线：(0,-18) → (0,18) → (0,0) → (-26,0) → (26,0) → (0,0)，全程约 176 m。

`
FAST-LIO2 运行正常：/b2/lio/points 8.5 Hz、/Odometry 8.4 Hz、/cloud_registered 8.5 Hz
地图：factory_map_lio.pgm 630×470（0.10 m/px，63 m × 47 m），5425 帧 /scan 累积
     占用 23569 px、空闲 226385 px、未知 46146 px
LIO 里程计 vs 仿真真值：
      单程 18 m 时偏差 ~0.2 m；整圈（176 m）结束时 x 偏差约 1.6 m（无回环闭合）
`

与真值 `factory_map（红色）的叠加对比见 docs/images/lio_map_overlay.png：
罐区、变电站、制氧站、泵房、围栏的形状都对得上，但整体有约 1.6 m 的平移漂移
——这是 FAST-LIO2 没有回环闭合导致的累积误差。

### 后续可做

1. 在 LIO 里程计上叠加回环闭合（或把 /scan 交给 slam_toolbox 做位姿图），
   把 2D 地图拉回真值；
2. 用 /Odometry 替代 AMCL 作为 Nav2 的定位输入（大场地上比 AMCL 稳）。
