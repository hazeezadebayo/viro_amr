#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
import time
import threading

class KinematicsValidator(Node):
    def __init__(self):
        super().__init__('kinematics_validator')
        self.publisher_ = self.create_publisher(Twist, '/diff_drive_controller/cmd_vel_unstamped', 10)
        self.subscription = self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.lock = threading.Lock()
        
        self.wheel_radius = 0.0325

    def joint_state_callback(self, msg):
        with self.lock:
            for i, name in enumerate(msg.name):
                if name == 'left_wheel_joint':
                    self.left_pos = msg.position[i]
                elif name == 'right_wheel_joint':
                    self.right_pos = msg.position[i]

    def run_test(self, linear_v, angular_v, duration, label):
        print(f"\n[TEST: {label}] Linear={linear_v}m/s, Angular={angular_v}rad/s (Wait {duration}s)")
        
        # Capture start state
        time.sleep(1.0)
        with self.lock:
            start_l, start_r = self.left_pos, self.right_pos
        
        # Publish command
        twist = Twist()
        twist.linear.x = linear_v
        twist.angular.z = angular_v
        
        end_time = time.time() + duration
        while time.time() < end_time:
            self.publisher_.publish(twist)
            time.sleep(0.1)
            
        # Stop
        self.publisher_.publish(Twist())
        time.sleep(1.0) # Wait for settling

        # Results
        with self.lock:
            final_l, final_r = self.left_pos, self.right_pos
        
        d_l = (final_l - start_l) * self.wheel_radius
        d_r = (final_r - start_r) * self.wheel_radius
        dist = (d_l + d_r) / 2.0
        
        expected = linear_v * duration
        error = abs(dist - expected)
        
        print(f"Expected: {expected:.3f}m | Actual: {dist:.3f}m | Error: {error:.3f}m")
        if error < 0.1:
            print("STATUS: PASS ✅")
            return True
        else:
            print("STATUS: FAIL ❌")
            return False

def main():
    rclpy.init()
    validator = KinematicsValidator()
    
    # Spin in a background thread to catch all messages
    spin_thread = threading.Thread(target=rclpy.spin, args=(validator,), daemon=True)
    spin_thread.start()
    
    # Test 1: 2m Straight
    validator.run_test(0.5, 0.0, 4.0, "STRAIGHT 2M")
    
    # Test 2: Point Turn (90 deg ~ 1.57 rad)
    # At 0.5 rad/s, we need 3.14 seconds
    validator.run_test(0.0, 0.5, 3.14, "TURN 90 DEG")
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
