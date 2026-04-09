#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PointStamped, Point
from visualization_msgs.msg import Marker
import time
import threading

class CovPlannerTest(Node):
    def __init__(self):
        super().__init__('cov_planner_test')
        self.map_pub = self.create_publisher(OccupancyGrid, '/global_costmap/costmap', 10)
        self.click_pub = self.create_publisher(PointStamped, '/clicked_point', 10)
        self.marker_sub = self.create_subscription(Marker, 'path_coverage_marker', self.marker_callback, 10)
        self.test_passed = False

    def marker_callback(self, msg):
        if msg.ns == "path":
            self.test_passed = True

    def run_test_sequence(self):
        # Wait for node to be ready
        time.sleep(2)
        
        # Publish mock map
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.1
        grid.info.width = 100
        grid.info.height = 100
        grid.data = [0] * (100 * 100)
        self.map_pub.publish(grid)
        
        time.sleep(1)
        
        # Click polygon
        points = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0), (0.05, 0.05)]
        for x, y in points:
            p = PointStamped()
            p.header.stamp = self.get_clock().now().to_msg()
            p.header.frame_id = 'map'
            p.point = Point(x=float(x), y=float(y), z=0.0)
            self.click_pub.publish(p)
            print(f"Mock Click: ({x}, {y})")
            time.sleep(0.5)

def main():
    rclpy.init()
    node = CovPlannerTest()
    
    # Run test logic in a separate thread
    test_thread = threading.Thread(target=node.run_test_sequence)
    test_thread.start()
    
    print("Waiting for Coverage Planner API validation (timeout 25s)...")
    
    start_time = time.time()
    while rclpy.ok() and not node.test_passed:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - start_time > 25.0:
            print("Coverage Planner Test TIMEOUT!")
            break
    
    if node.test_passed:
        print("Viro Coverage Planner API Validation PASSED!")
    
    rclpy.shutdown()
    test_thread.join()
    exit(0 if node.test_passed else 1)

if __name__ == '__main__':
    main()
