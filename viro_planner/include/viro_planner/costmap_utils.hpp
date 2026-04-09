#ifndef VIRO_PLANNER__COSTMAP_UTILS_HPP_
#define VIRO_PLANNER__COSTMAP_UTILS_HPP_

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <cstdint>

namespace viro_nav {

class CostmapUtils
{
public:
    CostmapUtils() = default;

    bool isValidNode(
        const nav_msgs::msg::OccupancyGrid & costmap,
        uint32_t x, uint32_t y);

    uint32_t calcGridIndex(const nav_msgs::msg::OccupancyGrid & costmap, uint32_t x, uint32_t y);
    double calcGridPosition(double index, double resolution);
};

} // namespace viro_nav

#endif // VIRO_PLANNER__COSTMAP_UTILS_HPP_