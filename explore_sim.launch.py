"""Start TurtleBot3, live mapping, and Nav2 with unknown cells blocked."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    settings = RewrittenYaml(
        source_file=str(nav2 / 'params/nav2_params.yaml'),
        param_rewrites={'planner_server.ros__parameters.GridBased.allow_unknown': 'false'},
        convert_types=True,
    )
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch/tb3_simulation_launch.py')),
            launch_arguments={
                'slam': 'True', 'headless': 'True', 'use_rviz': 'False',
                'autostart': 'True', 'use_composition': 'False', 'params_file': settings,
            }.items(),
        ),
    ])
