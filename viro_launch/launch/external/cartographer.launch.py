"""
cartographer.launch.py
Launches cartographer_node + occupancy grid publisher.
Included by cartographer_slam.launch.py.

To save a map after mapping:
  ros2 run nav2_map_server map_saver_cli \
    -f /home/viro_ws/src/viro/viro_launch/maps/my_cartographer_map \
    --ros-args -p save_map_timeout:=10000.0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import ThisLaunchFileDir


def generate_launch_description():
    viro_launch_dir = get_package_share_directory('viro_launch')

    use_sim_time        = LaunchConfiguration('use_sim_time', default='true')
    cartographer_config_dir = LaunchConfiguration(
        'cartographer_config_dir',
        default=os.path.join(viro_launch_dir, 'config', 'external'))
    configuration_basename = LaunchConfiguration(
        'configuration_basename', default='lds_2d.lua')
    resolution          = LaunchConfiguration('resolution', default='0.05')
    publish_period_sec  = LaunchConfiguration('publish_period_sec', default='1.0')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation clock'),
        DeclareLaunchArgument('cartographer_config_dir',
                              default_value=cartographer_config_dir,
                              description='Full path to Cartographer config directory'),
        DeclareLaunchArgument('configuration_basename',
                              default_value=configuration_basename,
                              description='Name of the Lua config file for Cartographer'),
        DeclareLaunchArgument('resolution', default_value=resolution,
                              description='Resolution of the occupancy grid'),
        DeclareLaunchArgument('publish_period_sec', default_value=publish_period_sec,
                              description='OccupancyGrid publishing period'),

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'transform_tolerance': 0.1,
            }],
            arguments=[
                '-configuration_directory', cartographer_config_dir,
                '-configuration_basename', configuration_basename,
            ]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/occupancy_grid.launch.py']),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'resolution': resolution,
                'publish_period_sec': publish_period_sec,
            }.items()),
    ])
