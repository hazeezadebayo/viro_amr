"""
nav2.launch.py
Nav2 autonomous navigation mode for Viro AMR with Ignition Gazebo.

Intended to be launched via multi_mode.launch.py with mode:=nav2,
which handles: Gazebo, robot spawn, ros_ign_bridge, robot_state_publisher,
static TF (world -> map).

This file adds only:
  - Nav2 bringup (AMCL + costmaps + planners + controllers)
  - RViz2 with Nav2 top-down view (optional)

Usage:
  Override map path:
    ros2 launch viro_launch multi_mode.launch.py mode:=nav2 \
      map:=/home/viro_ws/src/viro/viro_launch/maps/my_cartographer_map.yaml

  Override Nav2 params:
    ros2 launch viro_launch multi_mode.launch.py mode:=nav2 \
      params_file:=/path/to/custom_nav2_params.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    viro_launch_dir = get_package_share_directory('viro_launch')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_launch_dir  = os.path.join(nav2_bringup_dir, 'launch')

    external_config_dir = os.path.join(viro_launch_dir, 'config', 'external')

    default_map      = os.path.join(viro_launch_dir, 'maps', 'environment_map.yaml')
    params_basic           = os.path.join(external_config_dir, 'basic_params.yaml')
    params_keepout         = os.path.join(external_config_dir, 'basic_params_keepout.yaml')
    
    # Selection logic for the default params file
    use_keepout  = LaunchConfiguration('use_keepout', default='false')
    default_params = PythonExpression([
        "'", params_keepout, "'",
        " if '", use_keepout, "' == 'true' else ",
        "'", params_basic, "'"
    ])

    ekf_params_path  = os.path.join(external_config_dir, 'ekf_params.yaml')
    twist_mux_params_path = os.path.join(external_config_dir, 'twist_mux_params.yaml')
    collision_params_path = os.path.join(external_config_dir, 'collision_monitor_params.yaml')
    rviz_config      = os.path.join(external_config_dir, 'nav2_default_topdownview.rviz')

    use_sim_time   = LaunchConfiguration('use_sim_time', default='true')
    use_rviz       = LaunchConfiguration('rviz', default='true')
    use_ekf        = LaunchConfiguration('use_ekf', default='false')
    map_path       = LaunchConfiguration('map', default=default_map)
    # Robust parameter file selection: handle potential empty strings or 'none' from top-level launch
    params_file_raw = LaunchConfiguration('params_file', default='none')
    params_file = PythonExpression([
        "'", default_params, "'",
        " if '", params_file_raw, "' == 'none' or '", params_file_raw, "' == '' else ",
        "'", params_file_raw, "'"
    ])
    slam           = LaunchConfiguration('slam', default='False')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation clock'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Launch RViz2 with Nav2 top-down view'),
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='Enable EKF (robot_localization) filter'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to map YAML file'),
        DeclareLaunchArgument('use_keepout', default_value='false',
                              description='Use params with keepout zones enabled'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Full path to Nav2 params file'),
        DeclareLaunchArgument('slam', default_value='False',
                              description='Run SLAM instead of localization'),

        # Nav2 standard bringup - Orchestrated with dynamic parameters (handles Keepout toggle internally)
        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(nav2_launch_dir, 'bringup_launch.py')),
                    launch_arguments={
                        'slam':         slam,
                        'map':          map_path,
                        'use_sim_time': use_sim_time,
                        'params_file':  params_file,
                        'autostart':    'True',
                        'use_composition': 'False',
                        'use_robot_state_pub': 'False',
                    }.items()),
                SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'),
            ],
        ),

        # Robot Localization (EKF) - Temporarily disabled for diagnostic testing
        Node(
            condition=IfCondition(use_ekf),
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params_path, {'use_sim_time': use_sim_time}],
            remappings=[('/odometry/filtered', '/odom')]
        ),

        # RF2O Laser Odometry (Fusing into EKF via /lidar_odom)
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'laser_scan_topic': '/scan',
                'odom_topic': '/lidar_odom',
                'publish_tf': False,
                'base_frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 20.0,
                'odom_sign': -1.0
            }],
            arguments=['--ros-args', '--log-level', 'rf2o_laser_odometry:=ERROR']
        ),

        # Twist Mux
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[twist_mux_params_path, {'use_sim_time': use_sim_time}],
            remappings=[('/cmd_vel_out', '/cmd_vel')]
        ),

        # Keepout and Speed Limit Filters (KEEPOUT Infrastructure)
        Node(
            condition=IfCondition(use_keepout),
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_costmap_filters',
            output='screen',
            emulate_tty=True,
            parameters=[{'use_sim_time': use_sim_time},
                        {'autostart': True},
                        {'node_names': ['filter_mask_server', 'costmap_filter_info_server',
                                        'speed_filter_mask_server', 'speed_costmap_filter_info_server']}]
        ),

        Node(
            condition=IfCondition(use_keepout),
            package='nav2_map_server',
            executable='map_server',
            name='filter_mask_server',
            output='screen',
            emulate_tty=True,
            parameters=[params_file]),

        Node(
            condition=IfCondition(use_keepout),
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='costmap_filter_info_server',
            output='screen',
            emulate_tty=True,
            parameters=[params_file]),

        Node(
            condition=IfCondition(use_keepout),
            package='nav2_map_server',
            executable='map_server',
            name='speed_filter_mask_server',
            output='screen',
            emulate_tty=True,
            parameters=[params_file]),

        Node(
            condition=IfCondition(use_keepout),
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='speed_costmap_filter_info_server',
            output='screen',
            emulate_tty=True,
            parameters=[params_file]),

        # Collision Monitor
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('nav2_collision_monitor'), 'launch', 'collision_monitor_node.launch.py')),
            launch_arguments={'params_file': collision_params_path,
                              'use_sim_time': use_sim_time}.items()),

        # Coverage Planner (Always launch with Nav2 for convenience)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('viro_coverage_planner'), 'launch', 'path_coverage.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items()),

        # Optional RViz2 with Nav2 top-down view (Direct Node for stability)
        Node(
            condition=IfCondition(use_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-d', rviz_config]),

    ])
