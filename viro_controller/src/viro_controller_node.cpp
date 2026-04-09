#include "viro_controller/viro_controller_node.hpp"
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std;

/* ============================================================
 * PathProcessor implementation
 * ============================================================*/
nav_msgs::msg::Path PathProcessor::downsample(const nav_msgs::msg::Path& path, int interval)
{
    nav_msgs::msg::Path downsampled;
    downsampled.header = path.header;
    if (interval <= 0) interval = 1;
    for (size_t i = 0; i < path.poses.size(); i += interval) {
        downsampled.poses.push_back(path.poses[i]);
    }
    return downsampled;
}

pair<vector<double>, vector<double>> PathProcessor::toXY(const nav_msgs::msg::Path& path)
{
    vector<double> x, y;
    for (const auto& pose : path.poses) {
        x.push_back(pose.pose.position.x);
        y.push_back(pose.pose.position.y);
    }
    return {x, y};
}

/* ============================================================
 * Constructor
 * ============================================================*/
ViroControllerNode::ViroControllerNode(const rclcpp::NodeOptions& options)
: Node("viro_controller", options)
{
    getParam();

    // Choose planner
    planner_ = std::make_unique<MPCPlanner>(dt_, horizon_, 0.5);

    // Choose controller
    controller_ = std::make_unique<PIDController>(1.0, 0.0, 0.1);

    initService();
}

/* ============================================================
 * Load parameters safely
 * ============================================================*/
void ViroControllerNode::getParam()
{
    this->declare_parameter("dt", 0.1);
    this->declare_parameter("horizon", 10);

    dt_ = this->get_parameter("dt").as_double();
    horizon_ = this->get_parameter("horizon").as_int();

    if (dt_ <= 0.0) dt_ = 0.1;
    if (horizon_ <= 0) horizon_ = 10;
}

/* ============================================================
 * Service setup
 * ============================================================*/
void ViroControllerNode::initService()
{
    srv_ = create_service<viro_nav_msgs::srv::GetTwist>(
        "get_twist",
        [&](const std::shared_ptr<viro_nav_msgs::srv::GetTwist::Request> req,
            std::shared_ptr<viro_nav_msgs::srv::GetTwist::Response> res)
        {
            res->twist = run(req->robot_pose, req->path);
        });
}

/* ============================================================
 * Run pipeline: planner -> controller
 * ============================================================*/
geometry_msgs::msg::TwistStamped ViroControllerNode::run(
    const geometry_msgs::msg::PoseStamped& pose,
    nav_msgs::msg::Path path)
{
    if (path.poses.empty()) {
        return geometry_msgs::msg::TwistStamped();
    }

    // Downsample path
    path = PathProcessor::downsample(path, 2);

    // Convert to XY
    auto path_xy = PathProcessor::toXY(path);

    // Robot pose: x, y, theta
    auto robot = make_tuple(
        pose.pose.position.x,
        pose.pose.position.y,
        tf2::getYaw(pose.pose.orientation)
    );

    // Planner computes raw velocities
    auto action = planner_->solve(robot, path_xy);

    // Controller refines
    return controller_->compute(action.first[0], action.second[0], pose);
}

/* ============================================================
 * Register as ROS2 component
 * ============================================================*/
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ViroControllerNode)