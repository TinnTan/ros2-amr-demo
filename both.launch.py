from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
def generate_launch_description():
    sender = Path(__file__).parent / 'src/amr_practice/amr_practice/hello_node.py'
    return LaunchDescription([
        Node(package='amr_practice', executable='listener',
            output='screen', emulate_tty=True),
        ExecuteProcess(cmd=['python3', str(sender)], output='screen'),
    ])
