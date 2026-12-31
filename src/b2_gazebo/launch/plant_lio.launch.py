"""Map the coverage plant in a separate session, starting at the main crossing."""
import os
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(__file__).resolve().parents[1]
    session = datetime.now().strftime('%Y%m%d_%H%M%S')
    output = Path.home() / 'b2_ws' / 'maps' / 'coverage_plant' / session
    os.environ.update(B2_COVERAGE='0', B2_MODEL='walklio', B2_PHYSICS='dynamic')
    return LaunchDescription([
        DeclareLaunchArgument('map_dir', default_value=str(output)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'sim_lio.launch.py')),
            launch_arguments={
                'world': str(share / 'worlds' / 'coverage_plant.world'),
                'map_dir': LaunchConfiguration('map_dir'),
                'map_name': 'coverage_plant_lio',
                'pcd_name': 'coverage_plant_lio_3d',
                # The old tour only scans the main roads.
                'tour': 'false',
                'x': '0.0', 'y': '0.0', 'yaw': '0.0',
            }.items()),
    ])
