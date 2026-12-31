#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
: "${ROS_LOG_DIR:?Set ROS_LOG_DIR to a new writable directory}"
mkdir -p "$ROS_LOG_DIR"
python3 integration/world.py "$ROS_LOG_DIR/joint.world"
export B2_MODEL=walkik B2_PLANT=1 B2_COVERAGE=1 B2_AVOIDANCE=predictive B2_BUMPER=on B2_PHYSICS=dynamic
export GAZEBO_MODEL_DATABASE_URI=""
exec ros2 launch b2_gazebo sim.launch.py x:=-5.4 y:=-5.6 yaw:=1.57079632679 \
    world:="$ROS_LOG_DIR/joint.world" gui:=false use_rviz:=false "$@"
