#!/usr/bin/env python3
"""步态演示入口：等价于 B2_MODEL=walk ros2 launch b2_gazebo sim.launch.py

  ros2 launch b2_gazebo sim_walk.launch.py
  ros2 launch b2_gazebo sim_walk.launch.py gui:=false
  ros2 launch b2_gazebo sim_walk.launch.py use_rviz:=false

控制器和步态节点由 sim.launch.py 在 model=walk 时自动拉起：
  t= 8s  joint_state_broadcaster
  t=10s  forward_position_controller
  t=12s  trot_gait（按 /odom 速度生成对角小跑）
"""

import os

# 必须在 include sim.launch.py 之前设置：那个文件在生成 launch 描述时才读环境变量
os.environ['B2_MODEL'] = 'walk'
os.environ.setdefault('B2_PHYSICS', 'dynamic')

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')

    declare_args = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
        }.items(),
    )

    return LaunchDescription(declare_args + [sim])
