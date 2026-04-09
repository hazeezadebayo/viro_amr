#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    declare_use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_odom_topic_arg = DeclareLaunchArgument('odom_topic', default_value='/odom')
    declare_scan_topic_arg = DeclareLaunchArgument('scan_topic', default_value='/scan')
    declare_num_particles_arg = DeclareLaunchArgument('num_particles', default_value='20')
    declare_map_resolution_arg = DeclareLaunchArgument('map_resolution', default_value='0.15')
    declare_rolling_window_arg = DeclareLaunchArgument('rolling_window', default_value='true')
    declare_rolling_window_radius_arg = DeclareLaunchArgument('rolling_window_radius', default_value='40.0')

    # Create the launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    num_particles = LaunchConfiguration('num_particles')
    map_resolution = LaunchConfiguration('map_resolution')
    rolling_window = LaunchConfiguration('rolling_window')
    rolling_window_radius = LaunchConfiguration('rolling_window_radius')

    return LaunchDescription([
        # Include the launch argument declarations
        declare_use_sim_time_arg,
        declare_odom_topic_arg,
        declare_scan_topic_arg,
        declare_num_particles_arg,
        declare_map_resolution_arg,
        declare_rolling_window_arg,
        declare_rolling_window_radius_arg,

        Node(
            package='viro_rbpf_slam',
            executable='rbpf_slam_node.py',
            name='rbpf_slam_node',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'odom_topic': odom_topic},
                {'scan_topic': scan_topic},
                {'num_particles': num_particles},
                {'map_resolution': map_resolution},
                {'rolling_window': rolling_window},
                {'rolling_window_radius': rolling_window_radius}
            ]
        )
    ])

