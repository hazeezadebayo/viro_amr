"""
cartographer_slam.launch.py
Cartographer 2D SLAM mode for Viro AMR with Ignition Gazebo.

Intended to be launched via multi_mode.launch.py with mode:=cartographer,
which handles: Gazebo, robot spawn, ros_ign_bridge, robot_state_publisher,
static TF (world -> map).

This file adds only:
  - Cartographer node (2D LiDAR SLAM)
  - Occupancy grid publisher
  - RViz2 with SLAM view (optional)

Teleop:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard

Save map after mapping:
  ros2 run nav2_map_server map_saver_cli \\
    -f /home/viro_ws/src/viro/viro_launch/maps/my_cartographer_map \\
    --ros-args -p save_map_timeout:=10000.0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    viro_launch_dir = get_package_share_directory('viro_launch')
    external_launch_dir  = os.path.join(viro_launch_dir, 'launch', 'external')
    external_config_dir  = os.path.join(viro_launch_dir, 'config', 'external')

    # Use the copied SLAM RViz config from viro_core
    rviz_config = os.path.join(external_config_dir, 'slam_default_view.rviz')

    use_sim_time            = LaunchConfiguration('use_sim_time', default='true')
    use_rviz                = LaunchConfiguration('rviz', default='true')
    cartographer_config_dir = LaunchConfiguration(
        'cartographer_config_dir',
        default=os.path.join(viro_launch_dir, 'config', 'external'))
    configuration_basename  = LaunchConfiguration(
        'configuration_basename', default='lds_2d.lua')
    resolution              = LaunchConfiguration('resolution', default='0.05')
    publish_period_sec      = LaunchConfiguration('publish_period_sec', default='1.0')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation clock'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Launch RViz2 with SLAM view'),
        DeclareLaunchArgument('cartographer_config_dir',
                              default_value=cartographer_config_dir,
                              description='Full path to Cartographer Lua config directory'),
        DeclareLaunchArgument('configuration_basename',
                              default_value=configuration_basename,
                              description='Lua config filename for Cartographer'),
        DeclareLaunchArgument('resolution', default_value=resolution,
                              description='Occupancy grid resolution'),
        DeclareLaunchArgument('publish_period_sec', default_value=publish_period_sec,
                              description='Occupancy grid publish period'),

        # Cartographer SLAM + occupancy grid
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(external_launch_dir, 'cartographer.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'cartographer_config_dir': cartographer_config_dir,
                'configuration_basename': configuration_basename,
                'resolution': resolution,
                'publish_period_sec': publish_period_sec,
            }.items()),

        # Optional RViz2 with SLAM default view
        Node(
            condition=IfCondition(use_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-d', rviz_config]),
    ])
