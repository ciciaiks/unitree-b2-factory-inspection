#!/bin/bash
source /opt/ros/humble/setup.bash
source $HOME/b2_ws/install/setup.bash

for ms in 0.13 0.22 0.30; do
  ros2 param set /trot_ik max_step $ms > /dev/null 2>&1
  timeout 5 gz model -m b2 -x 0 -y -5.5 -z 0.57 > /dev/null 2>&1
  sleep 2
  echo "===== max_step=$ms ====="
  timeout 14 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null 2>&1 &
  sleep 3
  python3 /tmp/cmd_log.py 2>/dev/null | head -4
  python3 /tmp/stats2.py 5 2>/dev/null
  wait
  grep -a "dbg " /tmp/rev_ok.log 2>/dev/null | tail -1 | grep -o "f=[0-9.]*" || true
  sleep 2
done
