import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('viro_nav_server')
    config_file = os.path.join(pkg_dir, 'config', 'viro_nav_server.yaml')

    return LaunchDescription([
        Node(
            package='viro_nav_server',
            executable='viro_nav_server_node',
            name='viro_nav_server',
            parameters=[config_file],
            output='screen'
        )
    ])
