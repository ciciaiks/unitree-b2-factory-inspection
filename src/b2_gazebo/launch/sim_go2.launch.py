#!/usr/bin/env python3
"""Go2 真实步态入口：等价于 B2_MODEL=go2 ros2 launch b2_gazebo sim.launch.py

和 B2 版（sim_physical）的区别：
  - 模型用官方 go2_description 的质量/惯量/碰撞（整机约 15 kg，比自建 B2 模型轻 5 倍）
  - 腿长 0.213 m、站高约 0.30 m
  - 其余（500 Hz 关节 PD、平面约束插件、trot_ik 步态）完全复用

启动：
  ros2 launch b2_gazebo sim_go2.launch.py
"""

import os

os.environ['B2_MODEL'] = 'go2'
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
        DeclareLaunchArgument('z', default_value='0.32'),
        DeclareLaunchArgument('yaw', default_value='3.14159265'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'z': LaunchConfiguration('z'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    return LaunchDescription(declare_args + [sim])
