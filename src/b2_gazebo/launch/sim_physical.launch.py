#!/usr/bin/env python3
"""真实步态入口：等价于 B2_MODEL=physical ros2 launch b2_gazebo sim.launch.py

和视觉步态的差别：
  - 模型重力开启，足端有高摩擦碰撞体；
  - 没有 planar_move，机身平面由 b2_planar_stabilizer 插件约束；
  - x/y 位移只能由腿蹬地产生，/odom 由插件发布。

启动：
  ros2 launch b2_gazebo sim_physical.launch.py
  ros2 launch b2_gazebo sim_physical.launch.py gui:=false

注意：这是 v1，步态节点沿用视觉步态那套正弦 trot。能不能"走起来"取决于
足端摩擦、控制增益和步频的配合，需要按实际表现调 trot_gait 的参数。
"""

import os

os.environ['B2_MODEL'] = 'physical'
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
            # 实测该步态沿 -x 推进；出生朝向转 180°，让"前进方向"就是机头方向
            'yaw': '3.14159265',
        }.items(),
    )

    return LaunchDescription(declare_args + [sim])
