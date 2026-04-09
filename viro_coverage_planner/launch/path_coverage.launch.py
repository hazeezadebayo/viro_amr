# USAGE:
# Terminal 1:
#$ . /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source install/setup.bash; ros2 launch viro_coverage_planner path_coverage.launch.py
# Terminal 2:
#$ . /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source install/setup.bash; ros2 run viro_core cpp_follower.py



import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    viro_coverage_planner_dir = get_package_share_directory('viro_coverage_planner')
    
    # Dynamic path to the waypoint YAML (Standard ROS share directory)
    default_yaml_path = os.path.join(viro_coverage_planner_dir, 'config', 'full_path_cov_poses.yaml')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),

        # 1. Path Coverage Generator Node
        Node(
            package='viro_coverage_planner',
            executable='path_coverage_node.py',
            name='path_coverage',
            output='screen',
            emulate_tty=True, # Force logs to show immediately
            parameters=[{
                "use_sim_time": use_sim_time,
                "boustrophedon_decomposition": True, # <!-- Whether to execute the boustrophedon decomposition --> default - "true"
                "robot_width": 0.30, # <!-- Width of each path --> default - "0.15"
                "costmap_max_non_lethal": 15, # <!-- Maximum costmap value to consider free --> default - "15"
                "base_frame": "base_footprint", # <!-- The robots base frame --> default - "base_link"
                "global_frame": "map",
                "min_wp_dist": 4.5,     # double <!-- The maximum distance between waypoints before a split can be considered --> default - "4.5"
                "num_points": 2,        # int <!-- The number of waypoints to put in every min_wp_dist --> default - "2"     
                "mode": 1,              # mode: [1 | 2 | 3]
                "scale_m1": 1.2,        # <!-- if mode [1]: double - overall path scale [smaller or bigger] relative to the robot's width parameter
                "border_drive": False,  # <!-- if mode [1]: bool - Drive around the polygon border first --> default - "false"
                "offset": 0.02,         # <!-- if mode [1]: double - add some fixed length to the horizontal and vertical lengths of the path.
                "bStartTop": False,     # <!-- if mode [1]: bool - line or path direction, top down or buttom up.
                "scale_m2_res": 0.27,     # <!-- if mode [2]: double - this defines strides or step size for which the path will be made --> default - "2"  
                "scale_m3": 8,          # <!-- if mode [3]: int - overall path scale [smaller or bigger] relative to the robot's width parameter
                
                # Input Parameters (Relative/Dynamic)
                "pose_yaml_file": default_yaml_path,
                "clicked_point_topic": "/clicked_point",
                "global_costmap_topic": "/global_costmap/costmap",
                "local_costmap_topic": "/local_costmap/costmap",
            }]
        ),

        # 2. Path Follower Node (Refined OOP version)
        Node(
            package='viro_coverage_planner',
            executable='cpp_follower.py',
            name='path_follower_refined',
            output='screen',
            emulate_tty=True, # Force logs to show immediately
            parameters=[{
                "use_sim_time": use_sim_time,
                "pose_yaml_file": default_yaml_path,
                "base_frame": "base_footprint",
                "map_frame": "map",
                "goal_dist_tol": 0.25,
                "goal_angle_tol_deg": 20.0,
            }]
        ),
    ])
