# b2_patrol

B2 四点自动巡检任务节点。基于 Nav2 的 `NavigateToPose` action，不依赖 `nav2_simple_commander`，Foxy/Humble 都能用。

## 功能

- 从 YAML 读取巡检点位（坐标、朝向、停留时间、是否环视），点位可随时改，不用改代码；
- 顺序导航到每个点位，到达后原地自转 360°（模拟摄像头环视）+ 停留；
- 单点失败自动重试（默认 2 次），仍失败则记 `FAILED` 并继续下一个点，不会让整个巡检卡死；
- 每完成一个点写一行 CSV：时间、圈次、点位、结果、耗时、重试次数、坐标；
- 发布 `/inspection_status`（`std_msgs/String`），终端和 RViz 都能看到进度；
- `loops` 控制巡检圈数，0 表示无限循环。

## 运行

```bash
# 已有一切在跑，只起巡检节点
ros2 run b2_patrol patrol_node --ros-args -p loops:=1

# 或者用 launch
ros2 launch b2_patrol patrol.launch.py loops:=2

# 换一份点位文件
ros2 launch b2_patrol patrol.launch.py waypoints_file:=/abs/path/waypoints.yaml
```

配合仿真的一键入口在 `b2_gazebo`：`ros2 launch b2_gazebo inspection_walkik.launch.py`。

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `waypoints_file` | `config/waypoints.yaml` | 点位文件 |
| `loops` | 0 | 巡检圈数，0 = 无限 |
| `max_retries` | 2 | 单点失败重试次数 |
| `spin_speed` | 0.6 | 环视角速度 rad/s |
| `spin_timeout` | 40.0 | 环视超时保护 s |
| `default_dwell` | 2.0 | 点位没写 dwell 时的默认停留 s |
| `log_dir` | `~/b2_patrol_logs` | 日志目录 |

## 点位文件

```yaml
frame_id: map
waypoints:
  - name: "A_配电柜"
    x: -8.0
    y: 3.4
    yaw: 1.5708
    dwell: 2.0
    spin: true
```

与 `b2_gazebo/worlds/factory.world` 里的酸罐区、变电站、制氧站、泵房管廊对应；
实际坐标见 `config/waypoints.yaml`。

## 状态机

```
WAIT_SERVER ──server ready──► NAVIGATING ──success──► SPINNING ──360°──► DWELLING
                                   │                                        │
                                   └──fail & retries left──┐                │
                                   └──fail (no retry)──► FAILED ────────────┤
                                                                            ▼
                                                                       下一点 / 下一圈 / FINISHED
```

## 输出示例

```
[1/4] 巡检点 A_配电柜 -> 导航中 (第 1 次尝试)
[1/4] 到达 A_配电柜，开始巡检
环视完成 (360.4°)
[1/4] A_配电柜 完成: SUCCESS，用时 18.6s
...
巡检结束：成功 4 / 4，日志 /home/xxx/b2_patrol_logs/patrol_20261117_160312.csv
```
