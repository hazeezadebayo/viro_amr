#ifndef VIRO_PLANNER__VIRO_PLANNER_NODE_HPP_
#define VIRO_PLANNER__VIRO_PLANNER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "viro_nav_msgs/srv/get_path.hpp"
#include "viro_planner/planner_core.hpp"
#include "viro_planner/path_smoother.hpp"
#include "viro_planner/costmap_utils.hpp"
struct Params {
    bool use_dijkstra;
    double update_path_weight;
    double smooth_path_weight;
    double iteration_delta_threshold;
    bool publish_searched_map;
};

namespace viro_nav {

class ViroPlannerNode : public rclcpp::Node
{
public:
    explicit ViroPlannerNode(const rclcpp::NodeOptions & options);

protected:
    void getParameters();
    void initPublishers();
    void initSubscribers();
    void initServices();

private:
    // ROS communication
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr search_map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_path_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Service<viro_nav_msgs::srv::GetPath>::SharedPtr get_path_srv_;

    // Planner core pointer (strategy pattern)
    std::unique_ptr<IPlanner> planner_;

    // Helpers
    CostmapUtils costmap_utils_;
    PathSmoother path_smoother_;

    // Parameters
    Params params_;

    // Map State
    nav_msgs::msg::OccupancyGrid latest_costmap_;
    bool costmap_received_{false};

    // Callbacks
    void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void getPathCallback(
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<viro_nav_msgs::srv::GetPath_Request> request,
        std::shared_ptr<viro_nav_msgs::srv::GetPath_Response> response);
};

} // namespace viro_nav

#endif // VIRO_PLANNER__VIRO_PLANNER_NODE_HPP_