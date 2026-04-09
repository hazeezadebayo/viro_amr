#ifndef VIRO_LOCALIZATION__VIRO_SCANMATCHING_HPP_
#define VIRO_LOCALIZATION__VIRO_SCANMATCHING_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Dense>
#include <vector>
#include <string>

namespace viro_nav {

/**
 * @class ViroScanMatching
 * @brief Simple ICP-based scan matching for laser odometry.
 */
class ViroScanMatching : public rclcpp::Node {
public:
    explicit ViroScanMatching(const rclcpp::NodeOptions & options);

private:
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void runICP(const std::vector<Eigen::Vector2d>& target, const std::vector<Eigen::Vector2d>& source, Eigen::Matrix2d& R, Eigen::Vector2d& t);
    void publishOdometry(const rclcpp::Time& stamp);

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    
    std::vector<Eigen::Vector2d> prev_scan_;
    rclcpp::Time last_stamp_;
    Eigen::Vector3d current_pose_;
    Eigen::Matrix2d R_total_;
    Eigen::Vector2d t_total_;

    std::string odom_frame_, base_frame_;
    int max_iterations_;
    double dist_threshold_;
};

} // namespace viro_nav

#endif // VIRO_LOCALIZATION__VIRO_SCANMATCHING_HPP_
