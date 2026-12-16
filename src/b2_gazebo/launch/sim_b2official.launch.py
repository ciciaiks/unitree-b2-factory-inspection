#!/usr/bin/env python3
"""官方 B2 模型 + 真实步态（力矩/位置 PD + 足端轨迹）

和 sim_physical.launch.py 的区别：
  - 用的是宇树官方 b2_description（惯量/限位真实，整机 74.6 kg）
  - 关节 PD 带积分项（ki），腿能稳定承重
  - 足端目标随实测机身高度自适应

启动：
  ros2 launch b2_gazebo sim_b2official.launch.py
"""

import os

os.environ['B2_MODEL'] = 'b2official'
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
        DeclareLaunchArgument('z', default_value='0.55'),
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
