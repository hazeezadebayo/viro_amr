import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # TL;DR: Distance constraints 
        # If map resolution is 0.05, then range of 1.0 in the scan message corresponds to a distance of 1 meter (or 20 grid cells) in the real world.
        DeclareLaunchArgument('min_range', default_value='0.12', description='Min laser distance'),
        DeclareLaunchArgument('max_range', default_value='3.5',  description='Max laser distance'),
        
        # TL;DR: Angular constraints (Radians)
        DeclareLaunchArgument('min_angle', default_value='0.0',     description='Start angle'),
        DeclareLaunchArgument('max_angle', default_value='6.28318', description='End angle (2*PI)'),
        
        # TL;DR: Performance settings
        DeclareLaunchArgument('sample_count',       default_value='360',  description='Beams per scan'),
        DeclareLaunchArgument('sampling_frequency', default_value='10.0', description='Hz'),
        
        # TL;DR: Coordinate frames
        DeclareLaunchArgument('map_topic', default_value='/map',      description='Source map'),
        DeclareLaunchArgument('frame_id',  default_value='base_scan', description='Laser origin frame'),
        DeclareLaunchArgument('use_sim_time', default_value='false',  description='Use simulation clock'),

        Node(
            package='viro_fake_lidar',
            executable='viro_fake_lidar_node',
            name='viro_fake_lidar',
            output='screen',
            parameters=[{
                'use_sim_time':       LaunchConfiguration('use_sim_time'),
                'min_range':          LaunchConfiguration('min_range'),
                'max_range':          LaunchConfiguration('max_range'),
                'min_angle':          LaunchConfiguration('min_angle'),
                'max_angle':          LaunchConfiguration('max_angle'),
                'sample_count':       LaunchConfiguration('sample_count'),
                'sampling_frequency': LaunchConfiguration('sampling_frequency'),
                'map_topic':          LaunchConfiguration('map_topic'),
                'frame_id':           LaunchConfiguration('frame_id'),
            }]
        )
    ])
