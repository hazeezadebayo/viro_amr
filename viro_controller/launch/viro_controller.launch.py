import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('viro_controller')
    config_file = os.path.join(pkg_dir, 'config', 'viro_controller.yaml')

    return LaunchDescription([
        Node(
            package='viro_controller',
            executable='viro_controller_node',
            name='viro_controller',
            parameters=[config_file],
            output='screen'
        )
    ])
