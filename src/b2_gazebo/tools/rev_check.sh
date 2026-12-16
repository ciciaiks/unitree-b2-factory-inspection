#!/bin/bash
source /opt/ros/humble/setup.bash
source $HOME/b2_ws/install/setup.bash

bash /tmp/clean.sh > /dev/null 2>&1
nohup setsid bash /tmp/run_walkik2.sh > /tmp/rev_ok.log 2>&1 < /dev/null &
sleep 32

echo "--- 节点 ---"
timeout 6 ros2 node list 2>/dev/null | grep trot
echo "--- 启动姿态 ---"
python3 /tmp/pose.py 2>/dev/null
echo "--- 直行 ---"
( sleep 2; timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null 2>&1 ) &
python3 /tmp/stats2.py 8 2>/dev/null
wait
python3 /tmp/pose.py 2>/dev/null
echo "--- 原地转 ---"
timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.6}}" > /dev/null 2>&1
sleep 1
python3 /tmp/pose.py 2>/dev/null
