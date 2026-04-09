import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('viro_localization')
    config_file = os.path.join(pkg_dir, 'config', 'viro_localization.yaml')
    bridge_config_file = os.path.join(pkg_dir, 'config', 'bridge.yaml')

    scan_topic_arg = DeclareLaunchArgument('scan_topic', default_value='/scan', description='Laser scan topic')
    initialpose_topic_arg = DeclareLaunchArgument('initialpose_topic', default_value='/initialpose', description='Initial pose topic')
    camera_topic_arg = DeclareLaunchArgument('camera_topic', default_value='/camera/rgb/image_raw', description='Camera topic')
    imu_topic_arg = DeclareLaunchArgument('imu_topic', default_value='/imu', description='IMU topic')

    return LaunchDescription([
        scan_topic_arg,
        initialpose_topic_arg,
        camera_topic_arg,
        imu_topic_arg,
        Node(
            package='viro_localization',
            executable='viro_mcl_node',
            name='viro_mcl_node',
            parameters=[
                config_file,
                {'scan_topic': LaunchConfiguration('scan_topic')},
                {'initialpose_topic': LaunchConfiguration('initialpose_topic')}
            ],
            output='screen'
        ),
        Node(
            package='viro_localization',
            executable='viro_vio_node',
            name='viro_vio_node',
            parameters=[
                {'camera_topic': LaunchConfiguration('camera_topic')},
                {'imu_topic': LaunchConfiguration('imu_topic')}
            ],
            output='screen',
            condition=IfCondition(
                PythonExpression([
                    "'", LaunchConfiguration('camera_topic'), "' != '' and '", 
                    LaunchConfiguration('imu_topic'), "' != ''"
                ])
            )
        ),
        Node(
            package='viro_localization',
            executable='viro_scanmatching_node',
            name='viro_scanmatching_node',
            parameters=[
                {'scan_topic': LaunchConfiguration('scan_topic')}
            ],
            output='screen'
        )
    ])
