import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('viro_v_dock')
    
    v_dock_node = Node(
        package='viro_v_dock',
        executable='viro_v_dock_node',
        name='viro_v_dock_node',
        output='screen',
        parameters=[{
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'cmd_vel_topic': 'cmd_vel_dock',
            'use_icp': True,
            'linear_velocity': 0.05,
            'angular_velocity': 0.1,
            'required_length': 0.4
        }]
    )

    return LaunchDescription([
        v_dock_node
    ])
