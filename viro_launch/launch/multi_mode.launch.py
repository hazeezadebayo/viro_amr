#!/usr/bin/env python3
"""
multi_mode.launch.py — Viro AMR unified launch entry point.

Modes:
  viro_slam     — Viro custom RBPF SLAM (default)
  viro_nav      — Viro custom navigation stack
  slam          — Google Cartographer 2D SLAM via cartographer_ros
  nav2          — Nav2 autonomous navigation (AMCL + BT navigator)

Usage:
  ros2 launch viro_launch multi_mode.launch.py mode:=viro_slam
  ros2 launch viro_launch multi_mode.launch.py mode:=slam
  ros2 launch viro_launch multi_mode.launch.py mode:=nav2 \
      map:=/home/viro_ws/src/viro/maps/my_cartographer_map.yaml
  ros2 launch viro_launch multi_mode.launch.py mode:=viro_nav

use_sim:=false can be used to skip Gazebo (e.g. when launching from entrypoint.sh).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             ExecuteProcess, OpaqueFunction,
                             SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    viro_launch_dir = get_package_share_directory('viro_launch')
    mode      = context.launch_configurations['mode']
    use_sim   = context.launch_configurations['use_sim'].lower() == 'true'
    use_sim_str = 'true' if use_sim else 'false'
    use_ekf   = mode in ['nav2', 'viro_nav']
    use_keepout = context.launch_configurations.get('use_keepout', 'false').lower() == 'true'
    use_fake_lidar = context.launch_configurations.get('use_fake_lidar', 'false').lower() == 'true'

    viro_description_dir = get_package_share_directory('viro_description')

    world_path      = os.path.join(viro_launch_dir, 'worlds', 'viro_world.sdf')
    robot_urdf_path = os.path.join(viro_description_dir, 'turtlebot3', 'model.urdf.xacro')
    robot_sdf_path  = os.path.join(viro_description_dir, 'turtlebot3', 'model.sdf')
    
    # Process Xacro with use_sim argument
    robot_description_content = Command([
        'xacro ', robot_urdf_path, 
        ' use_sim:=', context.launch_configurations['use_sim'],
        ' serial_port:=', context.launch_configurations['serial_port'],
        ' baud_rate:=', context.launch_configurations['baud_rate']
    ])

    actions = []

    # 1. Resource Path (Include both description and worlds for mesh discovery)
    resource_path = f"{viro_description_dir}:{os.path.join(viro_launch_dir, 'worlds')}"
    actions.append(SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path))

    if use_sim:
        # 2. Gazebo
        actions.append(ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', world_path],
            output='screen'
        ))

        # 3. Spawn Robot (with delay to ensure Gazebo is up)
        actions.append(TimerAction(
            period=5.0,
            actions=[Node(
                package='ros_ign_gazebo',
                executable='create',
                arguments=['-entity', 'burger', '-file', robot_sdf_path,
                           '-x', '-2.0', '-y', '-0.5', '-z', '0.01'],
                parameters=[{'use_sim_time': use_sim}],
                output='screen'
            )]
        ))

        # 4. Bridge: Ignition → ROS
        actions.append(Node(
            package='ros_ign_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                '/odom/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
                '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                '/camera/rgb/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/camera/rgb/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            ],
            # If EKF is on, Gazebo redirects odom and hides its TF.
            # If EKF is off(default), Gazebo provides the primary odom and TF.
            remappings=[('/odom', '/odom_sim')] if use_ekf else [('/odom/tf', '/tf')],
            parameters=[{'use_sim_time': use_sim}],
            output='screen'
        ))

        # 5. Unpause Simulation (Crucial for Clock)
        actions.append(TimerAction(
            period=8.0,
            actions=[ExecuteProcess(
                cmd=['ign', 'service', '-s', '/world/empty/control',
                     '--reqtype', 'ignition.msgs.WorldControl',
                     '--reptype', 'ignition.msgs.Boolean',
                     '--timeout', '2000', '--req', 'pause: false'],
                output='screen'
            )]
        ))

    # 6. Robot State Publisher (common to all modes)
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'use_sim_time': use_sim, 
            'robot_description': robot_description_content,
            'publish_frequency': 50.0
        }],
        output='screen'
    ))

    # 7. Hardware Interface (Only if NOT in sim)
    if not use_sim:
        controllers_file = os.path.join(viro_launch_dir, 'config', 'external', 'amr_controllers.yaml')
        
        # Controller Manager Node
        actions.append(Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                {'robot_description': robot_description_content},
                controllers_file
            ],
            remappings=[
                ('/diff_drive_controller/odom', '/odom_sim' if use_ekf else '/odom'),
                ('/diff_drive_controller/cmd_vel_unstamped', '/cmd_vel')
            ],
            output='screen'
        ))

        # Spawners
        actions.append(Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen'
        ))

        actions.append(Node(
            package='controller_manager',
            executable='spawner',
            arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
            output='screen'
        ))

    # 8. Fake Lidar (Optional, typically for hardware testing without real sensor)
    if not use_sim and use_fake_lidar:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('viro_fake_lidar'), 'launch', 'viro_fake_lidar.launch.py')),
            launch_arguments={
                'frame_id': 'base_scan',
                'sample_count': '270',
                'sampling_frequency': '10.0',
                'use_sim_time': use_sim_str
            }.items()
        ))

    # 9. Static TF: world → map (common to all modes)
    actions.append(Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
        parameters=[{'use_sim_time': use_sim}],
        output='screen'
    ))

    # 8. Mode-specific launch
    external_dir = os.path.join(viro_launch_dir, 'launch', 'external')

    if mode == 'viro_slam':
        actions.append(IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(viro_launch_dir, 'launch', 'viro_slam.launch.xml')),
            launch_arguments={
                'use_ekf': 'true' if use_ekf else 'false',
                'use_sim_time': use_sim_str
            }.items()
        ))
    elif mode == 'viro_nav':
        actions.append(IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(viro_launch_dir, 'launch', 'viro_nav.launch.xml')),
            launch_arguments={
                'use_ekf': 'true' if use_ekf else 'false',
                'use_sim_time': use_sim_str
            }.items()
        ))
    elif mode == 'slam':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(external_dir, 'cartographer_slam.launch.py')),
            launch_arguments={'use_sim_time': use_sim_str}.items()
        ))
    elif mode == 'nav2':
        nav2_args = {'use_sim_time': use_sim_str}
        map_path    = context.launch_configurations.get('map', '')
        params_file_config = context.launch_configurations.get('params_file', '')
        
        if map_path:
            nav2_args['map'] = map_path
        if params_file_config and params_file_config.strip() != 'none':
            nav2_args['params_file'] = params_file_config
        
        # Pass use_ekf and use_keepout to nav2 launch
        nav2_args['use_ekf'] = 'true' if use_ekf else 'false'
        nav2_args['use_keepout'] = 'true' if use_keepout else 'false'

        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(external_dir, 'nav2.launch.py')),
            launch_arguments=nav2_args.items()
        ))
    else:
        raise RuntimeError(
            f"Unknown mode '{mode}'. Valid modes: viro_slam, viro_nav, slam, nav2")

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='viro_slam',
            description='Launch mode: viro_slam | viro_nav | slam | nav2'),
        DeclareLaunchArgument(
            'use_sim', default_value='true',
            description='Start Ignition Gazebo and bridge (set false to skip sim)'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(get_package_share_directory('viro_launch'), 'maps', 'environment_map.yaml'),
            description='(nav2 mode) Full path to map YAML file'),
        DeclareLaunchArgument(
            'params_file', default_value='none',
            description='(nav2 mode) Full path to Nav2 params file (Overrides dynamic selection)'),
        DeclareLaunchArgument(
            'use_keepout', default_value='false',
            description='(nav2 mode) Use params with keepout zones enabled'),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Serial port for the real hardware interface'),
        DeclareLaunchArgument(
            'baud_rate', default_value='115200',
            description='Baud rate for the real hardware interface'),
        DeclareLaunchArgument(
            'use_fake_lidar', default_value='false',
            description='Use static map ray-casting as a fake lidar source'),
        OpaqueFunction(function=launch_setup)
    ])
