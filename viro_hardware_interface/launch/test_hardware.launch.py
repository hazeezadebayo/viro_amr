import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 1. Package Directories
    hwi_pkg = get_package_share_directory('viro_hardware_interface')
    
    # 2. Launch Arguments (Passed through to amr_bringup)
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/pts/dummy',
        description='Virtual Serial Port path (PTY slave)'
    )

    # 3. Include Authoritative Bringup
    # This avoids repetition of Node definitions
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(hwi_pkg, 'launch', 'amr_bringup.launch.py')
        ),
        launch_arguments={
            'serial_port': LaunchConfiguration('serial_port')
        }.items()
    )

    return LaunchDescription([
        serial_port_arg,
        bringup_launch
    ])
