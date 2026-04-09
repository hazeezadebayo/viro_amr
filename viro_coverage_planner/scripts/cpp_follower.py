#!/usr/bin/env python3

import os
import yaml
import math
import rclpy
from dataclasses import dataclass
from typing import List, Dict, Optional
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, Quaternion, Pose
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray, Marker
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
import tf2_ros
from geometry_msgs.msg import TransformStamped


@dataclass
class Waypoint:
    """Encapsulates a single robotic waypoint with position and orientation."""
    index: int
    x: float
    y: float
    z_quat: float
    w_quat: float
    
    def to_pose_stamped(self, frame_id: str = 'map') -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.orientation.z = self.z_quat
        pose.pose.orientation.w = self.w_quat
        return pose

class WaypointManager:
    """Handles loading waypoints from YAML and managing their spatial visualization."""
    def __init__(self, logger):
        self.logger = logger
        self.waypoints: List[Waypoint] = []

    def load_from_yaml(self, file_path: str) -> bool:
        try:
            if not os.path.exists(file_path):
                # Don't log ERROR here as it might be generated later
                self.logger.info(f"Waypoint file not yet available at: {file_path}")
                return False
            
            with open(file_path, 'r') as f:
                data = yaml.safe_load(f)
            
            self.waypoints = []
            for i, (key, p_info) in enumerate(data.items()):
                if not isinstance(p_info, dict) or 'position' not in p_info:
                    continue
                
                wp = Waypoint(
                    index=i,
                    x=float(p_info['position']['x']),
                    y=float(p_info['position']['y']),
                    z_quat=float(p_info['orientation']['z']),
                    w_quat=float(p_info['orientation']['w'])
                )
                self.waypoints.append(wp)
            
            self.logger.info(f"Successfully loaded {len(self.waypoints)} waypoints.")
            return True
        except Exception as e:
            self.logger.error(f"Failed to parse YAML: {e}")
            return False

    def get_marker_array(self, current_idx: int, frame_id: str = 'map') -> MarkerArray:
        marker_array = MarkerArray()
        for wp in self.waypoints:
            marker = Marker()
            marker.header.frame_id = frame_id
            marker.id = wp.index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = wp.x
            marker.pose.position.y = wp.y
            marker.pose.orientation.z = wp.z_quat
            marker.pose.orientation.w = wp.w_quat
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            marker.color.a = 1.0
            # Green for visited, Red for pending
            marker.color.r = 0.0 if wp.index < current_idx else 1.0
            marker.color.g = 1.0 if wp.index < current_idx else 0.0
            marker_array.markers.append(marker)
        return marker_array

class NavigationInterface:
    """Agnostic Navigation Interface using direct Action and Service clients."""
    def __init__(self, node: Node):
        self.node = node
        self.logger = node.get_logger()
        self.nav_to_pose_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.clear_global_svc = node.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.clear_local_svc = node.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        
        self.goal_handle = None
        self._last_sent_wp_idx = -1
        self._is_server_finished = False

    def is_goal_reached(self):
        """Returns True if the current goal has been reported as SUCCEEDED by the server."""
        return self._is_server_finished

    def send_goal(self, waypoint: Waypoint):
        # Senior approach: Don't spam the same goal if we already sent it for this waypoint
        if self._last_sent_wp_idx == waypoint.index:
            return
            
        if not self.nav_to_pose_client.wait_for_server(timeout_sec=0.1):
            self.logger.warning("NavigateToPose server not available. Waiting...", throttle_duration_sec=10.0)
            return

        pose = waypoint.to_pose_stamped()
        pose.header.stamp = self.node.get_clock().now().to_msg()
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose
        
        self.logger.info(f"Sending goal for waypoint {waypoint.index}...")
        self._is_server_finished = False # Reset for new goal
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._goal_response_callback)
        self._last_sent_wp_idx = waypoint.index

    def _goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.logger.error("Goal rejected by server.")
            return
        
        # Monitor success asynchronously
        self.goal_handle.get_result_async().add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, future):
        from action_msgs.msg import GoalStatus
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._is_server_finished = True
        else:
            self._is_server_finished = False

    def cancel(self):
        # Reset tracking flags immediately to prevent ghost commands
        self._last_sent_wp_idx = -1
        self._is_server_finished = False

        if self.goal_handle:
            self.logger.info("Releasing Navigation Server (Goal Cancelled/Reached)...")
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def clear_costmaps(self):
        self.logger.info("Clearing all costmaps...")
        # Non-blocking service calls
        if self.clear_global_svc.wait_for_service(timeout_sec=0.1):
            self.clear_global_svc.call_async(ClearEntireCostmap.Request())
        if self.clear_local_svc.wait_for_service(timeout_sec=0.1):
            self.clear_local_svc.call_async(ClearEntireCostmap.Request())

class PathFollowerNode(Node):
    """
    High-rigor Path Follower using Clean Architecture principles.
    Uses Odometry for state estimation and Nav2 for path execution.
    """
    def __init__(self):
        super().__init__('path_follower_refined')

        # Parameters
        self.declare_parameter('pose_yaml_file', '')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('goal_dist_tol', 0.25)
        self.declare_parameter('goal_angle_tol_deg', 40.0)
        self.declare_parameter('recovery_timeout', 200.0)

        config = {
            'path_yaml': self.get_parameter('pose_yaml_file').value,
            'base_frame': self.get_parameter('base_frame').value,
            'map_frame': self.get_parameter('map_frame').value,
            'dist_tol': self.get_parameter('goal_dist_tol').value,
            'angle_tol': math.radians(self.get_parameter('goal_angle_tol_deg').value),
            'timeout': self.get_parameter('recovery_timeout').value
        }

        # Components
        self.wp_manager = WaypointManager(self.get_logger())
        self.nav_interface = NavigationInterface(self)
        
        # TF Components
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # State
        self.is_following = False
        self.current_wp_idx = 0
        self.last_progress_time = self.get_clock().now()

        if not self.wp_manager.load_from_yaml(config['path_yaml']):
            self.get_logger().warn(f"Path YAML not found at {config['path_yaml']}. Waiting for generation...")

        # Interface Setup
        from viro_nav_msgs.srv import CoverageControl
        self.control_srv = self.create_service(CoverageControl, 'follower_control', self._handle_control)
        
        self.marker_pub = self.create_publisher(MarkerArray, '/cpp_markers', 10)
        self.timer = self.create_timer(1.0, lambda: self._control_loop(config))

    def _handle_control(self, request, response):
        cmd = request.command.lower()
        if cmd == "start":
            # Ensure fresh start: Cancel any current navigation immediately
            self.nav_interface.cancel()
            
            # Force re-load of the waypoint file from disk to capture new generation
            path_yaml = self.get_parameter('pose_yaml_file').value
            self.get_logger().info(f"Re-fetching waypoints from {path_yaml}...")
            
            if not self.wp_manager.load_from_yaml(path_yaml):
                response.success = False
                response.message = f"Failed to start: Path YAML missing or invalid at {path_yaml}."
                return response
            
            # Reset mission state for a fresh start
            self.current_wp_idx = 0
            self.is_following = True
            self.last_progress_time = self.get_clock().now()
            
            num_wps = len(self.wp_manager.waypoints)
            self.get_logger().info(f"Follower STARTED. Loaded {num_wps} waypoints.")
            response.success = True
            response.message = f"Follower started with {num_wps} waypoints."
        elif cmd == "stop" or cmd == "cancel":
            self.is_following = False
            self.nav_interface.cancel()
            self.get_logger().info("Follower STOPPED via service.")
            response.success = True
            response.message = "Follower stopped."
        else:
            response.success = False
            response.message = f"Unknown command: {cmd}"
        return response

    def _get_robot_pose(self, config):
        """Looks up the current robot pose using TF."""
        try:
            now = rclpy.time.Time()
            transform: TransformStamped = self.tf_buffer.lookup_transform(
                config['map_frame'],
                config['base_frame'],
                now,
                timeout=Duration(seconds=0.1)
            )
            return transform
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warning(f"TF Lookup failed: {e}", throttle_duration_sec=5.0)
            return None


    def _control_loop(self, config):
        if not self.is_following:
            return
            
        if self.current_wp_idx >= len(self.wp_manager.waypoints):
            if self.current_wp_idx >= len(self.wp_manager.waypoints):
                 self.get_logger().info("All waypoints completed. Mission accomplished.", throttle_duration_sec=30.0)
            return

        # Visualization
        self.marker_pub.publish(self.wp_manager.get_marker_array(self.current_wp_idx))

        target = self.wp_manager.waypoints[self.current_wp_idx]
        
        # Geographic State (TF-based)
        robot_tf = self._get_robot_pose(config)
        if robot_tf is None:
            return

        robot_pos = robot_tf.transform.translation
        robot_rot = robot_tf.transform.rotation

        # Geometry Logic
        dist = math.sqrt((target.x - robot_pos.x)**2 + 
                         (target.y - robot_pos.y)**2)
        
        _, _, target_yaw = self._quat_to_euler(target.z_quat, target.w_quat)
        _, _, current_yaw = self._quat_to_euler(robot_rot.z, robot_rot.w)
        angle_err = self._angle_diff(target_yaw, current_yaw)

        # State Transition (Multi-Layered Check)
        self_reached = dist < config['dist_tol'] and angle_err < config['angle_tol']
        server_reached = self.nav_interface.is_goal_reached()

        if self_reached or server_reached:
            msg = f"Target {self.current_wp_idx+1} Reached!"
            if server_reached and not self_reached:
                msg += " (via Navigator Result)"
            
            self.get_logger().info(msg)
            
            self.current_wp_idx += 1
            self.last_progress_time = self.get_clock().now()
            
            # If this was the final waypoint, stop the robot explicitly
            if self.current_wp_idx >= len(self.wp_manager.waypoints):
                self.get_logger().info("Mission Complete (Final Waypoint Reached)!")
                self.nav_interface.cancel()
                self.is_following = False
                return

            # Agnostic Preemption: Re-fetch the NEXT target and fall through to send_goal
            # This sends the new goal in the same tick, preempting the old one instantly.
            target = self.wp_manager.waypoints[self.current_wp_idx]
        
        # Informative Periodic Status
        self.get_logger().info(
            f"Following: WP {self.current_wp_idx+1}/{len(self.wp_manager.waypoints)} | "
            f"Dist: {dist:.2f}m (tol: {config['dist_tol']}m) | "
            f"AngleErr: {math.degrees(angle_err):.1f}° (tol: {math.degrees(config['angle_tol']):.1f}°)",
            throttle_duration_sec=10.0
        )

        # Log why transition is blocked if near goal
        if dist < config['dist_tol']:
            self.get_logger().info(
                f"Near target {self.current_wp_idx+1} (dist={dist:.2f}m < {config['dist_tol']}m), "
                f"but angle_err={math.degrees(angle_err):.1f}° > {math.degrees(config['angle_tol']):.1f}°. Waiting for orientation...",
                throttle_duration_sec=3.0
            )

        # Fault Tolerance
        if (self.get_clock().now() - self.last_progress_time) > Duration(seconds=config['timeout']):
            self.get_logger().warn("Stuck detected. Executing recovery...")
            self.nav_interface.clear_costmaps()
            self.last_progress_time = self.get_clock().now()

        # Command Dispatch
        self.nav_interface.send_goal(target)

    @staticmethod
    def _quat_to_euler(z, w):
        # Simplified for 2D (Yaw only)
        yaw = math.atan2(2.0 * (w * z), 1.0 - 2.0 * (z * z))
        return 0, 0, yaw

    @staticmethod
    def _angle_diff(a, b):
        """Returns the shortest distance between two angles in radians."""
        # result is in [-pi, pi]
        return abs(math.atan2(math.sin(a - b), math.cos(a - b)))

def main(args=None):
    rclpy.init(args=args)
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
