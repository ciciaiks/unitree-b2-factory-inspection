#!/bin/bash
# 端到端最终检查：启动 -> 直行 -> 停 -> 原地转 -> 边走边转
source /opt/ros/humble/setup.bash
source $HOME/b2_ws/install/setup.bash

bash /tmp/clean.sh > /dev/null 2>&1
nohup setsid bash /tmp/run_walkik2.sh > /tmp/final_e2e.log 2>&1 < /dev/null &
sleep 32

echo "--- 1. 启动姿态 ---"
python3 /tmp/pose.py 2>/dev/null

echo "--- 2. 直行 6 s ---"
( sleep 2; timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null 2>&1 ) &
python3 /tmp/stats2.py 8 2>/dev/null
wait
python3 /tmp/pose.py 2>/dev/null

echo "--- 3. 原地左转 2 s ---"
timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.6}}" > /dev/null 2>&1
sleep 1
python3 /tmp/pose.py 2>/dev/null

echo "--- 4. 边走边转 3 s ---"
( sleep 1; timeout 3 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.4}}" > /dev/null 2>&1 ) &
python3 /tmp/stats2.py 4 2>/dev/null
wait
python3 /tmp/pose.py 2>/dev/null
