#include "viro_localization/viro_scanmatching.hpp"
#include <rclcpp_components/register_node_macro.hpp>

namespace viro_nav {

ViroScanMatching::ViroScanMatching(const rclcpp::NodeOptions & options) : Node("viro_scanmatching_node", options) {
    this->declare_parameter<std::string>("scan_topic", "/scan");
    this->declare_parameter<std::string>("odom_frame", "odom");
    this->declare_parameter<std::string>("base_frame", "base_footprint");
    this->declare_parameter<int>("max_iterations", 20);
    this->declare_parameter<double>("dist_threshold", 0.5);

    std::string scan_topic = this->get_parameter("scan_topic").as_string();
    odom_frame_ = this->get_parameter("odom_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    max_iterations_ = this->get_parameter("max_iterations").as_int();
    dist_threshold_ = this->get_parameter("dist_threshold").as_double();

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, 10, std::bind(&ViroScanMatching::scanCallback, this, std::placeholders::_1));
    
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("lidar_odom", 10);

    current_pose_ = Eigen::Vector3d::Zero();
    R_total_ = Eigen::Matrix2d::Identity();
    t_total_ = Eigen::Vector2d::Zero();
}

void ViroScanMatching::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    std::vector<Eigen::Vector2d> current_scan;
    double angle = msg->angle_min;
    for (float range : msg->ranges) {
        if (std::isfinite(range) && range > msg->range_min && range < msg->range_max) {
            current_scan.push_back(Eigen::Vector2d(range * std::cos(angle), range * std::sin(angle)));
        }
        angle += msg->angle_increment;
    }

    if (prev_scan_.empty()) {
        prev_scan_ = current_scan;
        last_stamp_ = msg->header.stamp;
        return;
    }

    Eigen::Matrix2d R = Eigen::Matrix2d::Identity();
    Eigen::Vector2d t = Eigen::Vector2d::Zero();
    runICP(prev_scan_, current_scan, R, t);

    double dyaw = std::atan2(R(1,0), R(0,0));
    double cos_y = std::cos(current_pose_(2));
    double sin_y = std::sin(current_pose_(2));
    Eigen::Matrix2d R_world;
    R_world << cos_y, -sin_y, sin_y, cos_y;

    Eigen::Vector2d world_t = R_world * t;
    current_pose_(0) += world_t(0);
    current_pose_(1) += world_t(1);
    current_pose_(2) += dyaw;

    publishOdometry(msg->header.stamp);
    prev_scan_ = current_scan;
}

void ViroScanMatching::runICP(const std::vector<Eigen::Vector2d>& target, const std::vector<Eigen::Vector2d>& source, Eigen::Matrix2d& R, Eigen::Vector2d& t) {
    for (int iter = 0; iter < max_iterations_; ++iter) {
        std::vector<Eigen::Vector2d> src_corr, tgt_corr;
        for (const auto& s : source) {
            Eigen::Vector2d s_transformed = R * s + t;
            double min_dist = dist_threshold_;
            Eigen::Vector2d best_q;
            bool found = false;
            for (const auto& q : target) {
                double d = (s_transformed - q).norm();
                if (d < min_dist) {
                    min_dist = d;
                    best_q = q;
                    found = true;
                }
            }
            if (found) {
                src_corr.push_back(s);
                tgt_corr.push_back(best_q);
            }
        }
        if (src_corr.size() < 10) break;

        Eigen::Vector2d src_mean = Eigen::Vector2d::Zero();
        Eigen::Vector2d tgt_mean = Eigen::Vector2d::Zero();
        for (size_t i = 0; i < src_corr.size(); ++i) {
            src_mean += src_corr[i];
            tgt_mean += tgt_corr[i];
        }
        src_mean /= (double)src_corr.size();
        tgt_mean /= (double)tgt_corr.size();

        Eigen::Matrix2d W = Eigen::Matrix2d::Zero();
        for (size_t i = 0; i < src_corr.size(); ++i) {
            W += (src_corr[i] - src_mean) * (tgt_corr[i] - tgt_mean).transpose();
        }

        Eigen::JacobiSVD<Eigen::Matrix2d> svd(W, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix2d R_iter = svd.matrixV() * svd.matrixU().transpose();
        if (R_iter.determinant() < 0) {
            Eigen::Matrix2d V = svd.matrixV();
            V(0, 1) *= -1;
            V(1, 1) *= -1;
            R_iter = V * svd.matrixU().transpose();
        }
        Eigen::Vector2d t_iter = tgt_mean - R_iter * src_mean;
        if (std::isfinite(t_iter(0)) && std::isfinite(R_iter(0, 0))) {
            t = R_iter * t + t_iter;
            R = R_iter * R;
        } else {
            break;
        }
    }
}

void ViroScanMatching::publishOdometry(const rclcpp::Time& stamp) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = current_pose_(0);
    odom.pose.pose.position.y = current_pose_(1);
    tf2::Quaternion q;
    q.setRPY(0, 0, current_pose_(2));
    odom.pose.pose.orientation = tf2::toMsg(q);
    for (int i = 0; i < 36; i++) odom.pose.covariance[i] = 0.0;
    odom.pose.covariance[0] = 0.02;  // x
    odom.pose.covariance[7] = 0.02;  // y
    odom.pose.covariance[35] = 0.05; // yaw

    if (std::isfinite(current_pose_(0)) && std::isfinite(current_pose_(1)) && std::isfinite(current_pose_(2))) {
        odom_pub_->publish(odom);
    } else {
        RCLCPP_WARN(this->get_logger(), "Scan matching produced non-finite pose! Resetting...");
        current_pose_ = Eigen::Vector3d::Zero();
    }
}

} // namespace viro_nav

RCLCPP_COMPONENTS_REGISTER_NODE(viro_nav::ViroScanMatching)

// Standalone main fallback
