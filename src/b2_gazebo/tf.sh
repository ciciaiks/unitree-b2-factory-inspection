#!/bin/bash
source /opt/ros/humble/setup.bash
source $HOME/b2_ws/install/setup.bash
timeout 5 gz model -m b2 -x 0 -y -5.5 -z 0.57 > /dev/null 2>&1
sleep 2
timeout 20 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null 2>&1 &
sleep 3
python3 /tmp/trace_fl.py 2>/dev/null
wait
