"""Isolated static coverage demo. Do not run another base command source."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('b2_gazebo')
    os.environ.update(B2_MODEL='walkik', B2_COVERAGE='1', B2_AVOIDANCE='predictive',
                      B2_BUMPER='on', B2_PHYSICS='dynamic')
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='AB', choices=['A','B','AB']),
        DeclareLaunchArgument('speed', default_value='0.38'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch','sim.launch.py')), launch_arguments={
                'world': os.path.join(share,'worlds','coverage_ab.world'),
                'gui': LaunchConfiguration('gui'),
                'use_rviz': LaunchConfiguration('use_rviz')}.items()),
        Node(package='b2_gazebo', executable='ab_view.py', output='screen',
             parameters=[{'use_sim_time':True}]),
        TimerAction(period=12., actions=[
            Node(package='b2_gazebo', executable='ab_patrol.py', output='screen',
                 parameters=[{'use_sim_time':True, 'task':LaunchConfiguration('task'),
                              'speed':ParameterValue(LaunchConfiguration('speed'),value_type=float)}])])
    ])
