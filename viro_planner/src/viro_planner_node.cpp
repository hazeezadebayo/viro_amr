#include "viro_planner/viro_planner_node.hpp"

namespace viro_nav {

ViroPlannerNode::ViroPlannerNode(const rclcpp::NodeOptions & options)
    : Node("viro_planner_node", options)
{
    RCLCPP_INFO(this->get_logger(), "Initializing ViroPlannerNode...");

    getParameters();
    initPublishers();
    initSubscribers();
    initServices();

    // Default planner: A* (can be swapped with RRT, Dijkstra, etc.)
    planner_ = std::make_unique<AStarPlanner>();

    RCLCPP_INFO(this->get_logger(), "ViroPlannerNode initialized.");
}

// ================== Parameters ==================
void ViroPlannerNode::getParameters()
{
    // Load parameters from ROS param server
    params_.use_dijkstra = this->declare_parameter("use_dijkstra", false);
    params_.update_path_weight = this->declare_parameter("update_path_weight", 0.5);
    params_.smooth_path_weight = this->declare_parameter("smooth_path_weight", 0.1);
    params_.iteration_delta_threshold = this->declare_parameter("iteration_delta_threshold", 0.0001);
    params_.publish_searched_map = this->declare_parameter("publish_searched_map", true);

    RCLCPP_INFO(this->get_logger(), "Parameters loaded.");
}

// ================== Publishers ==================
void ViroPlannerNode::initPublishers()
{
    search_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "planner_searched_map", rclcpp::QoS(1).reliable());
    plan_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        "plan_path", rclcpp::QoS(1).reliable());
}

// ================== Subscribers ==================
void ViroPlannerNode::initSubscribers()
{
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/global_costmap/costmap", rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            costmapCallback(msg);
        });
}

// ================== Services ==================
void ViroPlannerNode::initServices()
{
    get_path_srv_ = this->create_service<viro_nav_msgs::srv::GetPath>(
        "get_path",
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<viro_nav_msgs::srv::GetPath_Request> request,
               std::shared_ptr<viro_nav_msgs::srv::GetPath_Response> response) {
                   getPathCallback(request_header, request, response);
               });
}

// ================== Callbacks ==================
void ViroPlannerNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    // Store the latest costmap for global planning
    RCLCPP_INFO(this->get_logger(), "Received new costmap.");
    latest_costmap_ = *msg;
    costmap_received_ = true;
}

void ViroPlannerNode::getPathCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<viro_nav_msgs::srv::GetPath_Request> request,
    std::shared_ptr<viro_nav_msgs::srv::GetPath_Response> response)
{
    (void)request_header; // unused

    RCLCPP_INFO(this->get_logger(), "Planning path from (%.2f, %.2f) to (%.2f, %.2f)...",
                request->start.pose.position.x,
                request->start.pose.position.y,
                request->goal.pose.position.x,
                request->goal.pose.position.y);

    // Use the latest received costmap, or an empty one if none received
    nav_msgs::msg::OccupancyGrid costmap;
    if (costmap_received_) {
        costmap = latest_costmap_;
    } else {
        RCLCPP_WARN(this->get_logger(), "No costmap received. Using empty default map.");
        costmap.info.width = 100;
        costmap.info.height = 100;
        costmap.info.resolution = 0.1;
        costmap.data.resize(costmap.info.width * costmap.info.height, 0);
    }

    // Call planner
    response->path = planner_->plan(
        request->start.pose.position.x,
        request->start.pose.position.y,
        request->goal.pose.position.x,
        request->goal.pose.position.y,
        costmap);

    // Smooth the path
    response->path = path_smoother_.smoothPath(
        response->path,
        params_.update_path_weight,
        params_.smooth_path_weight,
        params_.iteration_delta_threshold);

    plan_path_pub_->publish(response->path);

    RCLCPP_INFO(this->get_logger(), "Path planning completed. %zu waypoints generated.",
                response->path.poses.size());
}

} // namespace viro_nav

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(viro_nav::ViroPlannerNode)