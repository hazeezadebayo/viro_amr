#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
import math
import time

class RbpfSlamTest(Node):
    def __init__(self):
        super().__init__('rbpf_slam_test')
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.timer = self.create_timer(1.0, self.publish_data)
        self.test_passed = False

    def publish_data(self):
        # Publish static odom
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)

        # Publish simulated scan
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'base_scan'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2.0 * math.pi / 360.0
        scan.range_min = 0.1
        scan.range_max = 20.0
        scan.ranges = [5.0] * 360 # Circular room
        self.scan_pub.publish(scan)

    def map_callback(self, msg):
        if msg.data:
            self.test_passed = True

def main():
    rclpy.init()
    node = RbpfSlamTest()
    
    print("Waiting for RBPF SLAM API validation (timeout 15s)...")
    
    start_time = time.time()
    while rclpy.ok() and not node.test_passed:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - start_time > 15.0:
            print("SLAM Test TIMEOUT!")
            break
    
    if node.test_passed:
        print("Viro RBPF SLAM API Validation PASSED!")
    
    rclpy.shutdown()
    exit(0 if node.test_passed else 1)

if __name__ == '__main__':
    main()
