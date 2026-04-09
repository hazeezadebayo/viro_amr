import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Package Directories
    # Renamed from diffdrive_hardware to viro_hardware_interface
    pkg_share = get_package_share_directory('viro_hardware_interface')
    
    # 2. Paths to Config Files
    urdf_path = os.path.join(pkg_share, 'urdf', 'amr.urdf.xacro')
    controllers_path = os.path.join(pkg_share, 'config', 'amr_controllers.yaml')

    # 3. Launch Arguments
    # Added serial_port to allow for virtual/physical switching
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyACM0',
        description='Serial port for hardware interface'
    )

    # 4. Robot Description (Xacro)
    # Computed string for the robot_description parameter
    robot_description_content = Command([
        'xacro ', urdf_path, 
        ' serial_port:=', LaunchConfiguration('serial_port')
    ])

    # 5. Nodes
    return LaunchDescription([
        serial_port_arg,

        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description_content}]
        ),

        # Controller Manager (Orchestrator)
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                {'robot_description': robot_description_content}, 
                controllers_path
            ],
            output='screen'
        ),

        # Standardized Spawners (Matching amr_controllers.yaml)
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen'
        ),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
            output='screen'
        ),

    ])
