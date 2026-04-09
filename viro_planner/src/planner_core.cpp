#include "viro_planner/planner_core.hpp"
#include "viro_planner/costmap_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include <queue>
#include <map>
#include <algorithm>

namespace viro_nav {

// ================== A* Planner ==================
nav_msgs::msg::Path AStarPlanner::plan(
    double sx, double sy, double gx, double gy,
    const nav_msgs::msg::OccupancyGrid & costmap)
{
    auto motions = getMotionPrimitives();

    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = rclcpp::Time();

    // Grid size
    uint32_t width = costmap.info.width;
    uint32_t height = costmap.info.height;
    double resolution = costmap.info.resolution;

    // Convert positions to grid indices (accounting for origin)
    int32_t start_x = static_cast<int32_t>(std::round((sx - costmap.info.origin.position.x) / resolution));
    int32_t start_y = static_cast<int32_t>(std::round((sy - costmap.info.origin.position.y) / resolution));
    int32_t goal_x = static_cast<int32_t>(std::round((gx - costmap.info.origin.position.x) / resolution));
    int32_t goal_y = static_cast<int32_t>(std::round((gy - costmap.info.origin.position.y) / resolution));

    // Bounds check for start and goal
    start_x = std::clamp(start_x, 0, static_cast<int32_t>(width) - 1);
    start_y = std::clamp(start_y, 0, static_cast<int32_t>(height) - 1);
    goal_x = std::clamp(goal_x, 0, static_cast<int32_t>(width) - 1);
    goal_y = std::clamp(goal_y, 0, static_cast<int32_t>(height) - 1);

    Node start_node(static_cast<uint32_t>(start_x), static_cast<uint32_t>(start_y));
    Node goal_node(static_cast<uint32_t>(goal_x), static_cast<uint32_t>(goal_y));

    // Open and closed sets
    std::map<uint32_t, Node> open_set;
    std::map<uint32_t, Node> closed_set;

    CostmapUtils utils;

    open_set[calcGridIndex(start_node, width)] = start_node;

    // Motion expansion is already defined by motions at line 14

    while (!open_set.empty()) {
        // Select node with minimum cost + heuristic
        auto c_id = std::min_element(open_set.begin(), open_set.end(),
            [&](const auto & a, const auto & b) {
                return a.second.cost + heuristic(a.second, goal_node) <
                       b.second.cost + heuristic(b.second, goal_node);
            })->first;

        Node current = open_set[c_id];

        // Goal check
        if (current.x == goal_node.x && current.y == goal_node.y) {
            RCLCPP_INFO(rclcpp::get_logger("viro_planner"), "Goal reached!");
            goal_node.parent_index = current.parent_index;
            goal_node.cost = current.cost;
            break;
        }

        // Move current node to closed set
        open_set.erase(c_id);
        closed_set[c_id] = current;

        // Expand neighbors
        for (const auto & m : motions) {
            int32_t nx = static_cast<int32_t>(current.x) + std::get<0>(m);
            int32_t ny = static_cast<int32_t>(current.y) + std::get<1>(m);
            double cost = current.cost + std::get<2>(m);

            // Skip invalid nodes
            if (!utils.isValidNode(costmap, nx, ny)) continue;

            Node neighbor(nx, ny, cost, c_id);
            uint32_t n_id = calcGridIndex(neighbor, width);

            if (closed_set.find(n_id) != closed_set.end()) continue;

            // Insert or update in open set
            if (open_set.find(n_id) == open_set.end() || open_set[n_id].cost > cost) {
                open_set[n_id] = neighbor;
            }
        }
    }

    // Reconstruct path
    std::vector<Node> node_path;
    node_path.push_back(goal_node);
    int32_t parent = goal_node.parent_index;
    while (parent != -1) {
        Node n = closed_set[parent];
        node_path.push_back(n);
        parent = n.parent_index;
    }
    std::reverse(node_path.begin(), node_path.end());

    // Fill ROS Path message
    for (const auto & n : node_path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = n.x * costmap.info.resolution + costmap.info.origin.position.x;
        pose.pose.position.y = n.y * costmap.info.resolution + costmap.info.origin.position.y;
        path.poses.push_back(pose);
    }

    return path;
}

// ================== Helpers ==================
double AStarPlanner::heuristic(const Node & n1, const Node & n2, bool use_dijkstra)
{
    if (use_dijkstra) return 0.0;
    return std::hypot(static_cast<double>(n1.x) - n2.x, static_cast<double>(n1.y) - n2.y);
}

uint32_t AStarPlanner::calcGridIndex(const Node & node, uint32_t width)
{
    return node.y * width + node.x;
}

} // namespace viro_nav