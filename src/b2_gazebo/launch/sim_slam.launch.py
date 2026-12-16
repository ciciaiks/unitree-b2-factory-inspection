#!/usr/bin/env python3
"""仿真 + slam_toolbox 在线建图（用来生成 reference map）。

  ros2 launch b2_gazebo sim_slam.launch.py
  # 另开终端遥控走一圈
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  # 建完后保存
  ros2 run nav2_map_server map_saver_cli -f ~/b2_ws/src/b2_gazebo/maps/my_map
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')
    slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox_sim.yaml')

    use_rviz = LaunchConfiguration('use_rviz')
    gui = LaunchConfiguration('gui')

    declare_args = [
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_share, 'worlds', 'factory.world')),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_rviz': use_rviz,
            'gui': gui,
            'world': LaunchConfiguration('world'),
        }.items(),
    )

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params],
    )

    return LaunchDescription(
        declare_args
        + [
            sim,
            # 等模型 spawn 完成、/scan 有数据再开建图
            TimerAction(period=6.0, actions=[slam_toolbox]),
        ]
    )
