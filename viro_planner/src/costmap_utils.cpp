#include "viro_planner/costmap_utils.hpp"

namespace viro_nav {

bool CostmapUtils::isValidNode(
    const nav_msgs::msg::OccupancyGrid & costmap,
    uint32_t x, uint32_t y)
{
    // Check bounds
    if (x >= costmap.info.width || y >= costmap.info.height) return false;

    // Check obstacle
    uint32_t idx = calcGridIndex(costmap, x, y);
    if (costmap.data[idx] >= 100) return false;

    return true;
}

uint32_t CostmapUtils::calcGridIndex(
    const nav_msgs::msg::OccupancyGrid & costmap,
    uint32_t x, uint32_t y)
{
    return y * costmap.info.width + x;
}

double CostmapUtils::calcGridPosition(double index, double resolution)
{
    return index * resolution;
}

} // namespace viro_nav