#!/bin/bash
source /opt/ros/humble/setup.bash
source $HOME/b2_ws/install/setup.bash

bash /tmp/clean.sh > /dev/null 2>&1
nohup setsid bash /tmp/run_walkik.sh > /tmp/wikF.log 2>&1 < /dev/null &
sleep 30
( sleep 1; timeout 8 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null 2>&1 ) &
python3 /tmp/pair_log.py 2>/dev/null
wait
echo "== dbg =="
grep -a "dbg " /tmp/wikF.log | tail -4
