#!/bin/bash
source /opt/ros/humble/setup.bash
source $HOME/b2_ws/install/setup.bash
cd $HOME/b2_ws
export B2_MODEL=walkik
exec ros2 launch b2_gazebo sim.launch.py gui:=false use_rviz:=false z:=0.635 yaw:=0
