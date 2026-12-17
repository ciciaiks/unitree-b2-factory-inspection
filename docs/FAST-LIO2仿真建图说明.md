# FAST-LIO2 仿真建图说明

把实机上用的 FAST-LIO2（激光-惯性里程计）搬到 Gazebo 仿真里，让机器狗自己建图，
而不是用脚本生成的先验地图。

## 链路（默认：raw3d）

```
walklio 模型（b2_gazebo_walk_lio.urdf.xacro）
   ├── 16 线 3D 雷达  → /b2/lio/points_raw  (PointCloud2, lidar_link)
   └── 200 Hz IMU     → /b2/lio/imu_raw     (sensor_msgs/Imu, imu_link)
        ↓  b2_lio_adapter（补 intensity/time/ring；过滤 1 m 内自身点）
   ├── /b2/lio/points  (velodyne 风格 PointCloud2，给 FAST-LIO2)
   ├── /b2/lio/imu
   ├── /scan           (2D 激光，世界 0.25~1.5 m 高度带，lidar_link 系)
   └── /scan_body      (同一份 2D 激光，body 系，可选 2D 后端用)
        ↓  FAST-LIO2（fast_lio / fastlio_mapping）
   ├── /Odometry            (camera_init -> body)
   ├── TF camera_init -> body
   └── /cloud_registered    (camera_init 系**单帧完整 3D 点云**)
        ↓
   ├── b2_lio_map（默认 map_source=raw3d）
   │     /cloud_registered + /Odometry -> 完整点云投影 + 射线 -> /lio_map，服务 /save_lio_map
   ├── b2_lio_cloud_accum：/cloud_registered -> 体素去重累计 -> /b2/lio/map_accum（3D），服务 /save_lio_pcd
   └── （可选，slam_backend:=true）slam_toolbox 2D 后端 + b2_lio_map(map_source=slam3d/slam)
```

## 文件

| 文件 | 作用 |
|---|---|
| `urdf/b2_gazebo_walk_lio.urdf.xacro` | B2 模型 + 16 线 3D 雷达 + 200 Hz IMU |
| `scripts/b2_lio_adapter.py` | 点云/IMU 适配：补 `intensity/time/ring`，生成 `/scan`（lidar 系）与 `/scan_body`（body 系） |
| `scripts/b2_lio_map.py` | 2D 栅格：**`raw3d`（默认）**用完整 3D 点云投影 + FAST-LIO 位姿；另有 `raw`（log-odds 扫描）/`slam`/`slam3d`；服务 `/save_lio_map` |
| `scripts/b2_lio_cloud_accum.py` | 3D 累计地图：`/cloud_registered` 体素去重 -> `/b2/lio/map_accum`；服务 `/save_lio_pcd` |
| `scripts/map_tour.py` | 自动巡游（沿 N-S 路、东西主干道走一圈） |
| `rviz/lio.rviz` | FAST-LIO 专用 RViz（2D 栅格 + 累计 3D 点云 + 里程计） |
| `config/fastlio_b2sim.yaml` | FAST-LIO2 参数（`scan_line 16`、`point_filter_num 1`、`filter_size 0.25` 等） |
| `config/slam_toolbox_lio.yaml` | 可选 2D 回环后端参数（默认不启动） |
| `launch/sim_lio.launch.py` | 一键启动：场景 + 步态 + 传感器 + 适配器 + FAST-LIO + 建图 |
| `tools/make_map_viewer.py` | 生成离线 HTML 查看器（2D 栅格 + 3D 点云） |
| `src/FAST_LIO_ROS2/` | 上游 [Ericsii/FAST_LIO_ROS2](https://github.com/Ericsii/FAST_LIO_ROS2)（branch `ros2`） |
| `src/livox_ros_driver2/` | 仅消息接口（CustomMsg / CustomPoint），FAST-LIO 编译用 |

## 使用

```bash
# 1. 一键开始（自动巡游建图；默认 raw3d，不启动 slam_toolbox）
ros2 launch b2_gazebo sim_lio.launch.py
#   无界面：
ros2 launch b2_gazebo sim_lio.launch.py gui:=false use_rviz:=false

# 2. 等巡游结束，保存地图（生成 ~/b2_ws/maps/factory_map_lio.pgm + .yaml）
ros2 service call /save_lio_map std_srvs/srv/Trigger "{}"
#    同时保存累计 3D 点云（factory_map_lio_3d.pcd）：
ros2 service call /save_lio_pcd std_srvs/srv/Trigger "{}"

# 只想手动开车建图：
ros2 launch b2_gazebo sim_lio.launch.py tour:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3

# 启用（可选的）slam_toolbox 2D 后端做对比：
ros2 launch b2_gazebo sim_lio.launch.py slam_backend:=true
```

> 启动前建议先清残留进程：`bash src/b2_gazebo/tools/clean_all.sh`。

## 2D 地图生成（raw3d）与“重影/灰色”的处理

### 为什么不再用 slam_toolbox 给位姿

v2 曾用 slam_toolbox 做 2D 回环后端（`/scan_body` + FAST-LIO odom）。实测发现：
调好参数后的 FAST-LIO 自身在 176 m 巡游末端只漂 ~0.2 m，而 slam_toolbox 在
`map->camera_init` 上给出的修正（末端约 0.85 m 位置误差、**3.66° 航向误差**）反而把
LIO 的准确轨迹改坏了——2D 扫描太稀，扫描匹配把地图转歪了。所以**默认不再让 2D 后端
改位姿**（`slam_backend` 默认 `false`），2D 地图直接用 FAST-LIO 位姿 + 完整 3D 点云。

### raw3d 做法（和文档的 OctoMap 投影一致）

1. 订阅 `/cloud_registered` 的**完整 3D 点云**（camera_init 系，统一一个坐标系），
   高度带取 `ground_z + 0.25 ~ ground_z + 1.5 m`（`ground_z=-0.5`），带内**所有点**都标占用
   （不再只取每条射线最近点，信息量更大）；
2. 自由空间：对带内点做 2D 射线（默认隔 2 个点一条），**占用优先**——低矮物体后面能被上方
   穿过的射线判空，灰色盲区减少；
3. **保存/显示清理**（`clean_on_save/clean_publish=true`）：
   - 占用做 2 格膨胀，从图边界做连通填充，把**被障碍围住的未知区域并入占用**（保守、导航安全）；
   - 裁到占用 bbox + 5 格（0.5 m）边距，去掉外圈灰边；
   - 剩余灰色就是真正没观测到的区域（建筑/储罐内部、被遮挡的盲区）——文档的 OctoMap 图里
     同样有未知区，把它们全涂白/全涂黑都是不真实的。
4. 帧保持 `camera_init`（与 3D 累计点云一致）。

## 实测（同一巡游路线约 176 m，VM 无界面）

| | 初版（6800 帧） | v2 第二轮（slam 后端） | v3 raw3d（清理前） | **v3 raw3d（清理后）** |
|---|---|---|---|---|
| 2D 占用像素（0.10 m/格） | 31,215 | 15,124 | 8,609 | **19,931** |
| 空闲 / 未知像素 | 229,180 / 35,705 | 232,435 / 52,474 | 225,613 / 61,878 | **225,613 / 33,051** |
| 到真值障碍距离中位数 | 0.70 m | 0.30 m | 0.10 m | **0.00 m** |
| p90 / >0.5 m 比例 | 1.90 m / 57% | 1.00 m / 35% | 0.20 m / 0.2% | **0.10 m / 0%** |
| 3D 累计点云 | 375,031 | 395,348 | 408,220 | — |

- LIO 末端漂移约 **0.2 m**（调参后），清理后的 2D 图基本无重影；
- 灰色从 61,878（20.9%）清理到 33,051（11.9%），**剩余灰色都是未观测盲区**；
- 对比图（左：初版；右：v3 清理后）见 `docs/images/lio_map_2d_compare.png`；
- 离线查看：双击 `docs/lio_viewer/map_viewer.html`。

![优化前后 2D 地图对比](images/lio_map_2d_compare.png)

## RViz 显示

- `rviz/lio.rviz`（`sim_lio.launch.py` 自动使用）：固定系 `camera_init`，显示
  `/lio_map`（2D 栅格，来自 b2_lio_map）、`/b2/lio/map_accum`（累计 3D 点云，按高度上色）、
  `/Odometry`、`/path`、TF、Grid。
- 之前觉得“只有几个点”的原因：默认 RViz 配置是步态巡检的 `sim.rviz`（没有点云显示）；
  FAST-LIO 的 `/cloud_registered` 只是**单帧**（16 线约 3.9k 点）；自带的累计话题
  `/Laser_map` 由 `publish.map_en` 控制且长巡游会越积越大（默认关闭）。
  现在 `/b2/lio/map_accum` 由 `b2_lio_cloud_accum` 按 0.10 m 体素累计，每秒发布一次。
- 想看 `/map`（slam_toolbox 输出）时加 `slam_backend:=true`；`/lio_map` 则会切到 slam3d 模式。

## 查看保存好的 2D / 3D 地图

保存文件（VM `~/b2_ws/maps/`，仓库 `src/b2_gazebo/maps/`）：

| 文件 | 内容 |
|---|---|
| `factory_map_lio.pgm` + `.yaml` | 2D 占用栅格（raw3d 清理后，约 615×453，0.10 m/格） |
| `factory_map_lio_3d.pcd` | 累计 3D 点云（二进制 x y z，约 40.8 万点） |

**最省事：双击 `docs/lio_viewer/map_viewer.html`**（Windows 浏览器，不需要 ROS）：
左栏 2D 栅格、右栏累计 3D 点云（按高度上色），可拖动旋转 / 滚轮缩放 / 隐藏地面 / 保存截图。
它是自包含的（数据内嵌），由 `tools/make_map_viewer.py` 生成：

```bash
python3 make_map_viewer.py --pgm ../maps/factory_map_lio.pgm \
    --yaml ../maps/factory_map_lio.yaml --pcd ../maps/factory_map_lio_3d.pcd \
    --out ../../../docs/lio_viewer/map_viewer.html
```

![2D 地图](images/lio_map_2d.png)

![3D 累计点云](images/lio_map_3d.png)

其他方式：

```bash
# 2D 转 PNG
python3 -c "from PIL import Image; Image.open('factory_map_lio.pgm').save('factory_map_lio.png')"
# 或 map_server 加载 yaml 后在 RViz 看 /map

# 3D：拷回 Windows 用 CloudCompare / MeshLab / Open3D，或直接用上面的 HTML
scp b2vm:~/b2_ws/maps/factory_map_lio_3d.pcd .
```

## 关键参数（`config/fastlio_b2sim.yaml`）

```yaml
preprocess.lidar_type: 2          # Velodyne 风格 PointCloud2
preprocess.scan_line: 16
preprocess.timestamp_unit: 2      # 微秒
filter_size_surf: 0.25
filter_size_map: 0.25
max_iteration: 4
mapping.extrinsic_T: [0.34218, 0, 0.17851]   # 雷达在 IMU（base_link）系下的位置
mapping.extrinsic_R: 单位阵
mapping.extrinsic_est_en: false
```

`b2_lio_map` raw3d 关键参数：`resolution 0.10`、`height_min 0.25 / height_max 1.5`、
`ground_z -0.50`、`cloud_interval 0.2 s`、`ray_stride 2`、`clean_dilate 2`、`crop_margin 5`。

## 适配器要点

1. **补字段**：FAST-LIO 的 velodyne 分支按 `x,y,z,intensity,time,ring` 读点，Gazebo 的
   3D 雷达只有 `x,y,z`；适配器按垂直角补 `ring = round((atan2(z,r)+0.2618)/0.5236*15)`。
2. **逐点时间**：仿真一帧是“瞬时快照”，`time` 全置 0、仅最后一点置 1e-6 以触发
   `given_offset_time`；不做运动畸变补偿（0.3 m/s 时每帧位移 <3 cm）。
3. **2D 激光**：同一份点云按高度带 `-0.45 ~ +0.80 m`（约世界 0.25~1.5 m）压成 720 束
   LaserScan，给 `/scan`（Nav2/保险杠）和 `/scan_body`（可选 2D 后端）。
4. **去掉自身点**：过滤 1.0 m 以内的点（否则扫到机身/腿，`/scan` 会被自身点污染）。

## 已知限制

- FAST-LIO2 本身**没有回环闭合**：单圈（176 m）调参后漂 ~0.2 m，但多圈会累积；
  目前默认接受这一点（slam_toolbox 2D 后端实测反而引入更大误差，未启用）；
- 灰色（unknown）是真实未观测区域，无法凭空变白；想减少只能多开、绕到建筑/储罐背面；
- 3D 累计点云仍按 LIO 位姿累加在 `camera_init` 系，不做 2D 回环回改；
- 16 线 × 360 束 × 10 Hz 的 CPU 射线渲染占用较大，FAST-LIO 实测约 7.8 Hz；
- 2D 地图是高度带投影，不含完整 3D 高度信息（3D 见 `/cloud_registered`）。

## 后续可做

1. 若要多圈建图，需接真正的 3D 回环/位姿图（或换用更准的 3D 前端）来闭合累积漂移；
2. 用 `/Odometry` 替代 AMCL 作为 Nav2 的定位输入（大场地比 AMCL 稳）；
3. 雷达升级到 32 线（与实机一致）、地图分辨率 0.05 m，以进一步提高密度与精度（CPU 代价）。
