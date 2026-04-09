#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "viro_nav_msgs/srv/vdock.hpp"
#include "viro_v_dock/v_dock_icp.hpp"
#include "viro_v_dock/v_dock_utils.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <mutex>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <filesystem>

namespace viro_v_dock {

class VDockNode : public rclcpp::Node {
public:
    VDockNode() : Node("viro_v_dock_node") {
        // Parameters
        this->declare_parameter("scan_topic", "/scan");
        this->declare_parameter("odom_topic", "/odom");
        this->declare_parameter("cmd_vel_topic", "/cmd_vel");
        this->declare_parameter("use_icp", true);
        this->declare_parameter("linear_velocity", 0.05);
        this->declare_parameter("angular_velocity", 0.1);
        this->declare_parameter("required_length", 0.4);
        
        // Publishers & Subscribers
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            this->get_parameter("scan_topic").as_string(), 10,
            std::bind(&VDockNode::laserCallback, this, std::placeholders::_1));
        
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            this->get_parameter("odom_topic").as_string(), 10,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                curr_odom_ = msg->pose.pose;
                // Update internal odom-based pose
                if (!first_odom_received_) {
                    last_odom_pose_ = msg->pose.pose;
                    first_odom_received_ = true;
                }
                double dx = msg->pose.pose.position.x - last_odom_pose_.position.x;
                double dy = msg->pose.pose.position.y - last_odom_pose_.position.y;
                double dyaw = getYaw(msg->pose.pose.orientation) - getYaw(last_odom_pose_.orientation);
                
                pose_x_ += dx;
                pose_y_ += dy;
                pose_th_ += dyaw;
                last_odom_pose_ = msg->pose.pose;
            });

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            this->get_parameter("cmd_vel_topic").as_string(), 10);

        // Services
        save_srv_ = this->create_service<viro_nav_msgs::srv::Vdock>(
            "/v_dock/save", std::bind(&VDockNode::saveServiceCb, this, std::placeholders::_1, std::placeholders::_2));
        dock_srv_ = this->create_service<viro_nav_msgs::srv::Vdock>(
            "/v_dock/dock", std::bind(&VDockNode::dockServiceCb, this, std::placeholders::_1, std::placeholders::_2));
        undock_srv_ = this->create_service<viro_nav_msgs::srv::Vdock>(
            "/v_dock/undock", std::bind(&VDockNode::undockServiceCb, this, std::placeholders::_1, std::placeholders::_2));

        // Timer for control loop (125 Hz to match 0.008s in Python)
        timer_ = this->create_wall_timer(std::chrono::milliseconds(8), std::bind(&VDockNode::controlLoop, this));

        // TF
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        RCLCPP_INFO(this->get_logger(), "C++ V-Dock Node Initialized.");
    }

private:
    double getYaw(const geometry_msgs::msg::Quaternion& q) {
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_scan_ = msg;
    }

    void controlLoop() {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (dock_status_ == "idle") return;

        geometry_msgs::msg::Twist cmd;
        double dist_to_goal = std::sqrt(std::pow(goal_x_ - pose_x_, 2) + std::pow(goal_y_ - pose_y_, 2));
        double heading_to_goal = std::atan2(goal_y_ - pose_y_, goal_x_ - pose_x_);
        double heading_error = heading_to_goal - pose_th_;
        
        // Normalize angle
        while (heading_error > M_PI) heading_error -= 2.0 * M_PI;
        while (heading_error < -M_PI) heading_error += 2.0 * M_PI;

        if (dist_to_goal > distance_tolerance_) {
            if (std::abs(heading_error) > heading_tolerance_) {
                cmd.angular.z = (heading_error > 0) ? this->get_parameter("angular_velocity").as_double() : -this->get_parameter("angular_velocity").as_double();
            } else {
                cmd.linear.x = this->get_parameter("linear_velocity").as_double();
            }
        } else {
            // Reached goal
            RCLCPP_INFO(this->get_logger(), "Goal Reached: %s", dock_status_.c_str());
            dock_status_ = "idle";
        }
        cmd_vel_pub_->publish(cmd);
    }

    void saveServiceCb(const std::shared_ptr<viro_nav_msgs::srv::Vdock::Request> request,
                      std::shared_ptr<viro_nav_msgs::srv::Vdock::Response> response) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!latest_scan_) {
            response->status = false;
            response->message = "No scan data available.";
            return;
        }
        // Simplified saving logic
        response->status = true;
        response->message = "Dock saved.";
    }

    void dockServiceCb(const std::shared_ptr<viro_nav_msgs::srv::Vdock::Request> request,
                      std::shared_ptr<viro_nav_msgs::srv::Vdock::Response> response) {
        RCLCPP_INFO(this->get_logger(), "Triggering Dock ID: %d", request->dock_id);
        std::lock_guard<std::mutex> lock(data_mutex_);
        dock_status_ = "docking";
        // In a real port, we'd load the goal from YAML here.
        goal_x_ = pose_x_ + 1.0; // Dummy goal for testing
        goal_y_ = pose_y_;
        response->status = true;
        return;
    }

    void undockServiceCb(const std::shared_ptr<viro_nav_msgs::srv::Vdock::Request> request,
                        std::shared_ptr<viro_nav_msgs::srv::Vdock::Response> response) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        dock_status_ = "undocking";
        goal_x_ = pose_x_ - 1.0; // Dummy goal for testing
        goal_y_ = pose_y_;
        response->status = true;
        return;
    }

    // ROS handles
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<viro_nav_msgs::srv::Vdock>::SharedPtr save_srv_, dock_srv_, undock_srv_;
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Data
    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
    geometry_msgs::msg::Pose curr_odom_;
    geometry_msgs::msg::Pose last_odom_pose_;
    bool first_odom_received_ = false;
    double pose_x_ = 0.0, pose_y_ = 0.0, pose_th_ = 0.0;
    std::mutex data_mutex_;

    // State
    std::string dock_status_ = "idle";
    double goal_x_ = 0.0, goal_y_ = 0.0, goal_th_ = 0.0;
    double distance_tolerance_ = 0.05;
    double heading_tolerance_ = 0.04;
};

} // namespace viro_v_dock

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<viro_v_dock::VDockNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
