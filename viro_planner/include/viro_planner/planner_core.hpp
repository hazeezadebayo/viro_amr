#ifndef VIRO_PLANNER__PLANNER_CORE_HPP_
#define VIRO_PLANNER__PLANNER_CORE_HPP_

#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <memory>
#include <cmath>
#include <vector>

namespace viro_nav {

// Abstract interface for all planners
class IPlanner
{
public:
    virtual ~IPlanner() = default;

    /**
     * @brief Plan a path from start (sx, sy) to goal (gx, gy) given a costmap
     * @param sx Start x position (meters)
     * @param sy Start y position (meters)
     * @param gx Goal x position (meters)
     * @param gy Goal y position (meters)
     * @param costmap Occupancy grid map
     * @return Path message containing the computed path
     */
    virtual nav_msgs::msg::Path plan(
        double sx, double sy, double gx, double gy,
        const nav_msgs::msg::OccupancyGrid & costmap) = 0;
};

// Example implementation: A* planner
class AStarPlanner : public IPlanner
{
public:
    nav_msgs::msg::Path plan(
        double sx, double sy, double gx, double gy,
        const nav_msgs::msg::OccupancyGrid & costmap) override;


private:
    std::vector<std::tuple<int32_t, int32_t, double>> getMotionPrimitives() const
    {
        return {
            {1, 0, 1.0}, {0, 1, 1.0}, {-1, 0, 1.0}, {0, -1, 1.0},
            {1, 1, std::sqrt(2)}, {1, -1, std::sqrt(2)},
            {-1, 1, std::sqrt(2)}, {-1, -1, std::sqrt(2)}
        };
    }
    struct Node
    {
        uint32_t x, y;
        double cost;
        int32_t parent_index;
        Node() : x(0), y(0), cost(0.0), parent_index(-1) {}
        Node(uint32_t x_, uint32_t y_, double c = 0.0, int32_t p = -1)
            : x(x_), y(y_), cost(c), parent_index(p) {}
    };

    double heuristic(const Node & n1, const Node & n2, bool use_dijkstra = false);
    uint32_t calcGridIndex(const Node & node, uint32_t width);
};

} // namespace viro_nav

#endif // VIRO_PLANNER__PLANNER_CORE_HPP_