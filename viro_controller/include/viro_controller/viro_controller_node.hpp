#ifndef VIRO_CONTROLLER__VIRO_CONTROLLER_NODE_HPP_
#define VIRO_CONTROLLER__VIRO_CONTROLLER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "viro_nav_msgs/srv/get_twist.hpp"

#include "controller_core.hpp"
#include "controller_smoother.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <memory>
#include <vector>

/* ============================================================
 * 📌 PATH PROCESSOR
 * Downsamples and converts path into XY vectors
 * ============================================================*/
class PathProcessor
{
public:
    static nav_msgs::msg::Path downsample(const nav_msgs::msg::Path& path, int interval);
    static std::pair<std::vector<double>, std::vector<double>> toXY(const nav_msgs::msg::Path& path);
};

/* ============================================================
 * 📌 MAIN NODE
 * Orchestrates everything: planner + controller
 * ============================================================*/
class ViroControllerNode : public rclcpp::Node
{
public:
    explicit ViroControllerNode(const rclcpp::NodeOptions& options);

private:
    void getParam();
    void initService();

    geometry_msgs::msg::TwistStamped run(
        const geometry_msgs::msg::PoseStamped& pose,
        nav_msgs::msg::Path path);

private:
    rclcpp::Service<viro_nav_msgs::srv::GetTwist>::SharedPtr srv_;
    std::unique_ptr<Planner> planner_;       // MPC or LQR
    std::unique_ptr<Controller> controller_; // PID or P
    double dt_;
    int horizon_;
};

#endif // VIRO_CONTROLLER__VIRO_CONTROLLER_NODE_HPP_