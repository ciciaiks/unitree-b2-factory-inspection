#!/bin/bash
# 彻底清理所有仿真/导航残留进程（避免同名节点冲突导致 lifecycle 失败）
pkill -9 -f "ros2 launch" 2>/dev/null
pkill -9 -x map_server 2>/dev/null
pkill -9 -x amcl 2>/dev/null
pkill -9 -f nav2_ 2>/dev/null
pkill -9 -f "b2_patrol" 2>/dev/null
pkill -9 -f "b2_gazebo/lib/b2_gazebo" 2>/dev/null
pkill -9 -f "trot_ik" 2>/dev/null
pkill -9 -f "bumper_guard" 2>/dev/null
pkill -9 -f "robot_state_publisher" 2>/dev/null
pkill -9 -f "rviz2" 2>/dev/null
pkill -9 -x gzserver 2>/dev/null
pkill -9 -x gzclient 2>/dev/null
pkill -9 -f "ros2 topic pub" 2>/dev/null
sleep 1
echo "gzserver=$(pgrep -c -x gzserver)"
echo "nav2=$(pgrep -c -f nav2_ )"
echo "map_server=$(pgrep -c -x map_server)"
