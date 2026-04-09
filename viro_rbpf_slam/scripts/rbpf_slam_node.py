#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
import numpy as np
import math, copy
from viro_rbpf_slam.rbpf_slam_GridMap import *
from viro_rbpf_slam.rbpf_slam_ParticleFilter import *
import viro_rbpf_slam.rbpf_slam_utils as utils
from viro_rbpf_slam.rbpf_slam_icp import IterativeClosestPoint

class RbpfSlamNode(Node):
    def __init__(self):
        super().__init__('rbpf_slam_node')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('num_particles', 20)
        self.declare_parameter('map_resolution', 0.15) # Optimized for large scale
        self.declare_parameter('rolling_window', True)
        self.declare_parameter('rolling_window_radius', 40.0) # meters

        self.odom_topic = self.get_parameter('odom_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.num_particles = self.get_parameter('num_particles').value
        self.map_res = self.get_parameter('map_resolution').value
        self.rolling = self.get_parameter('rolling_window').value
        self.rolling_rad = self.get_parameter('rolling_window_radius').value

        # Motion thresholds
        self.linear_update = 0.1   # 10 cm
        self.angular_update = math.radians(5.0)  # 5 degrees
        
        # State
        self.last_slam_pose = None # odom pose [x, y, th_rad]
        self.last_odom_pose = None # odom pose [x, y, th_rad]
        self.accumulated_linear = 0.0
        self.accumulated_angular = 0.0
        
        self.current_scan = None
        self.best_p = None
        
        # SLAM Components
        self.bot_param = None
        self.pf = None
        self.icp = IterativeClosestPoint()

        # ROS Communication
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, 10)
        
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        map_qos = QoSProfile(
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            depth=1
        )
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', map_qos)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Update loop
        self.create_timer(0.1, self.update_loop)
        self.get_logger().info(f"RBPF SLAM VAS-Patch v1 (Res: {self.map_res}m, Rolling: {self.rolling})")

    def odom_cb(self, msg):
        self.last_msg_odom = msg
        curr_pose = self.get_pose_from_odom(msg)
        
        if self.last_odom_pose is None:
            self.last_odom_pose = curr_pose
            self.last_slam_pose = curr_pose

        # Publish TF at high frequency (odom rate) to prevent smears
        self.publish_tf()

    def scan_cb(self, msg):
        self.current_scan = msg
        if self.bot_param is None:
            # Initialize bot param
            sensor_size = len(msg.ranges)
            start_angle = math.degrees(msg.angle_min)
            end_angle = math.degrees(msg.angle_max)
            max_dist = msg.range_max
            self.bot_param = [sensor_size, start_angle, end_angle, max_dist, 0.0, 0.0]
            
            # Initialize PF at Origin
            initial_pose = [0.0, 0.0, 0.0]
            map_param = [1.0, -0.7, 10.0, -10.0]
            # --- VAS: Using adaptive resolution ---
            gmap = GridMap(map_param, gsize=self.map_res) 
            self.pf = ParticleFilter(initial_pose, self.bot_param, gmap, self.num_particles)
            self.best_p = self.pf.get_best_particle()
            self.get_logger().info("Particle Filter Initialized with VAS CoW Grid")
            # Publish initial map
            self.publish_map(self.best_p.gmap)

    def get_pose_from_odom(self, odom_msg):
        x = odom_msg.pose.pose.position.x
        y = odom_msg.pose.pose.position.y
        q = odom_msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return np.array([x, y, yaw])

    def update_loop(self):
        if self.pf is None or self.current_scan is None or not hasattr(self, 'last_msg_odom'):
            return

        curr_odom_pose = self.get_pose_from_odom(self.last_msg_odom)
        
        if self.last_odom_pose is None:
            self.last_odom_pose = curr_odom_pose
            self.last_slam_pose = curr_odom_pose
            return

        # 1. Update accumulated movement
        dx = curr_odom_pose[0] - self.last_odom_pose[0]
        dy = curr_odom_pose[1] - self.last_odom_pose[1]
        # Wrap dth to -pi to pi
        dth = math.atan2(math.sin(curr_odom_pose[2] - self.last_odom_pose[2]),
                         math.cos(curr_odom_pose[2] - self.last_odom_pose[2]))
        
        # Track total movement since last PF update
        self.accumulated_linear += math.sqrt(dx**2 + dy**2)
        self.accumulated_angular += abs(dth)
        
        # 2. SLAM Update if threshold met
        if self.accumulated_linear > self.linear_update or self.accumulated_angular > self.angular_update:
            # Calculate LOCAL delta since last SLAM update
            # T_prev_curr = T_world_prev^-1 * T_world_curr
            x1, y1, th1 = self.last_slam_pose
            
            # --- LOCAL ODOM DELTA ---
            dx_glob_odom = curr_odom_pose[0] - self.last_odom_pose[0] # Note: this is step delta
            # We actually want delta since last SLAM pose in odom frame
            # But the logic below uses df, ds, dth which are local.
            
            # Let's use the same logic as before but more robustly
            dx_glob = curr_odom_pose[0] - self.last_odom_pose[0]
            dy_glob = curr_odom_pose[1] - self.last_odom_pose[1]
            
            # This part is complex because we are mixing frames.
            # Simplified: just get the change in odom since last_odom_pose
            # and apply it to best_p.pos.
            
            # Local movement in odom frame (relative to last odom pose)
            df = dx_glob * math.cos(self.last_odom_pose[2]) + dy_glob * math.sin(self.last_odom_pose[2])
            ds = -dx_glob * math.sin(self.last_odom_pose[2]) + dy_glob * math.cos(self.last_odom_pose[2])
            dth = math.degrees(math.atan2(math.sin(curr_odom_pose[2] - self.last_odom_pose[2]), 
                                          math.cos(curr_odom_pose[2] - self.last_odom_pose[2])))
            
            scan_data = np.array(self.current_scan.ranges)
            scan_data[np.isinf(scan_data)] = self.current_scan.range_max
            
            
            # --- ICP Scan Matching (Stabilization Patch) ---
            # Extract local map as target cloud
            target_cloud = self.best_p.gmap.GetOccupiedPointCloud(
                center_m=[self.best_p.pos[0], self.best_p.pos[1]], radius_m=8.0, threshold=0.7
            )
            
            refined_delta = [df, ds, dth] # Default to odom
            
            if len(target_cloud) > 20:
                # Convert scan to local point cloud (at origin)
                local_scan_pts = utils.EndPoint([0,0,0], self.bot_param, scan_data)
                local_scan_pts = np.array(local_scan_pts)
                
                # Reset ICP state to prevent memory bloat
                from viro_rbpf_slam.rbpf_slam_icp import Array2D
                self.icp.trj_array = Array2D()
                
                self.icp.set_input_scan_cloud(local_scan_pts)
                self.icp.set_input_target_cloud(target_cloud)
                
                # Predict global pose based on PREVIOUS PARTICLE POSE (not odom)
                prev_px, prev_py, prev_pth_deg = self.best_p.pos
                prev_pth_rad = math.radians(prev_pth_deg)
                
                # Apply odom delta to the particle's map pose
                pred_x = prev_px + df * math.cos(prev_pth_rad) - ds * math.sin(prev_pth_rad)
                pred_y = prev_py + df * math.sin(prev_pth_rad) + ds * math.cos(prev_pth_rad)
                pred_th_rad = math.radians(prev_pth_deg + dth)
                
                # ICP uses radians for theta
                self.icp.perform_icp_scan_matching(pred_x, pred_y, pred_th_rad)
                p_ref = self.icp.get_estimated_pose()
                
                # Global delta between p_ref and prev_particle_pose
                dx_glob = p_ref.x - prev_px
                dy_glob = p_ref.y - prev_py
                
                # Rotate global dx, dy into the coordinate frame of the PREVIOUS PARTICLE
                refined_df = dx_glob * math.cos(prev_pth_rad) + dy_glob * math.sin(prev_pth_rad)
                refined_ds = -dx_glob * math.sin(prev_pth_rad) + dy_glob * math.cos(prev_pth_rad)
                refined_dth = math.degrees(math.atan2(math.sin(p_ref.th - prev_pth_rad), 
                                                      math.cos(p_ref.th - prev_pth_rad)))
                
                refined_delta = [refined_df, refined_ds, refined_dth]
                # self.get_logger().info(f"ICP Refined Delta (Corrected): {refined_delta}")

            # Feed PF with REFINE delta
            self.pf.Feed(refined_delta, scan_data)
            self.best_p = self.pf.get_best_particle()
            
            # Reset
            self.last_slam_pose = curr_odom_pose
            self.accumulated_linear = 0.0
            self.accumulated_angular = 0.0
            
            # Log results
            self.get_logger().info(f"SLAM Update: Best Pose={self.best_p.pos}")
            self.publish_map(self.best_p.gmap)

        self.last_odom_pose = curr_odom_pose
        # Removed publish_tf from here; now in odom_cb for higher frequency

    def publish_tf(self):
        if self.best_p is None or self.last_slam_pose is None: return
        
        # Current odom
        curr_odom = self.get_pose_from_odom(self.last_msg_odom)
        
        # Calculate transform between map and odom
        # This part remains standard.
        px, py, pth_rad = self.best_p.pos[0], self.best_p.pos[1], math.radians(self.best_p.pos[2])
        
        ox, oy, oth = curr_odom[0], curr_odom[1], curr_odom[2]
        drot = pth_rad - oth
        tx = px - ox * math.cos(drot) + oy * math.sin(drot)
        ty = py - ox * math.sin(drot) - oy * math.cos(drot)
        
        t = TransformStamped()
        t.header.stamp = self.last_msg_odom.header.stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = tx
        t.transform.translation.y = ty
        t.transform.rotation.z = math.sin(drot / 2.0)
        t.transform.rotation.w = math.cos(drot / 2.0)
        self.tf_broadcaster.sendTransform(t)

    def publish_map(self, gmap):
        rob_x, rob_y = self.best_p.pos[0], self.best_p.pos[1]
        
        if self.rolling:
            # ROLLING WINDOW LOGIC
            min_x_m, max_x_m = rob_x - self.rolling_rad, rob_x + self.rolling_rad
            min_y_m, max_y_m = rob_y - self.rolling_rad, rob_y + self.rolling_rad
            
            min_x, max_x = int(round(min_x_m/gmap.gsize)), int(round(max_x_m/gmap.gsize))
            min_y, max_y = int(round(min_y_m/gmap.gsize)), int(round(max_y_m/gmap.gsize))
        else:
            # BOUNDARY LOGIC
            if not hasattr(self, '_map_boundary'):
            # [min_x, max_x, min_y, max_y] in grid cells — grows outward only
                self._map_boundary = [0, 0, 0, 0]
            bnd = gmap.boundary
            self._map_boundary[0] = min(self._map_boundary[0], bnd[0])
            self._map_boundary[1] = max(self._map_boundary[1], bnd[1])
            self._map_boundary[2] = min(self._map_boundary[2], bnd[2])
            self._map_boundary[3] = max(self._map_boundary[3], bnd[3])
            
            pad = 10
            min_x, max_x = self._map_boundary[0] - pad, self._map_boundary[1] + pad
            min_y, max_y = self._map_boundary[2] - pad, self._map_boundary[3] + pad

        width  = max_x - min_x + 1
        height = max_y - min_y + 1

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = gmap.gsize
        msg.info.width  = width
        msg.info.height = height
        msg.info.origin.position.x = float(min_x * gmap.gsize)
        msg.info.origin.position.y = float(min_y * gmap.gsize)
        msg.info.origin.orientation.w = 1.0

        data = [-1] * (width * height)
        # Efficiently fill data from tiles
        # Calculate tile range for the window
        tx_start, tx_end = min_x // gmap.tile_size, max_x // gmap.tile_size
        ty_start, ty_end = min_y // gmap.tile_size, max_y // gmap.tile_size
        
        for tx in range(tx_start, tx_end + 1):
            for ty in range(ty_start, ty_end + 1):
                if (tx, ty) in gmap.tiles:
                    tile = gmap.tiles[(tx, ty)]
                    for (lx, ly), val in tile.data.items():
                        gx, gy = tx * gmap.tile_size + lx, ty * gmap.tile_size + ly
                        if min_x <= gx <= max_x and min_y <= gy <= max_y:
                            ix, iy = gx - min_x, gy - min_y
                            prob = np.exp(val) / (1.0 + np.exp(val))
                            data[iy * width + ix] = int(prob * 100)
        msg.data = data
        self.map_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RbpfSlamNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
