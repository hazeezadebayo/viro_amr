import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('viro_planner')
    config_file = os.path.join(pkg_dir, 'config', 'viro_planner.yaml')

    return LaunchDescription([
        Node(
            package='viro_planner',
            executable='viro_planner_node',
            name='viro_planner',
            parameters=[config_file],
            output='screen'
        )
    ])
