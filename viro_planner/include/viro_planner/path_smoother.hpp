#ifndef VIRO_PLANNER__PATH_SMOOTHER_HPP_
#define VIRO_PLANNER__PATH_SMOOTHER_HPP_

#include <nav_msgs/msg/path.hpp>

namespace viro_nav {

class PathSmoother
{
public:
    PathSmoother() = default;

    /**
     * @brief Smooth a raw path using iterative optimization.
     * @param path Path to be smoothed
     * @param update_weight Weight for original path adherence
     * @param smooth_weight Weight for smoothing between neighbors
     * @param threshold Iteration delta threshold
     * @return Smoothed path
     */
    nav_msgs::msg::Path smoothPath(
        const nav_msgs::msg::Path & path,
        double update_weight = 0.5,
        double smooth_weight = 0.1,
        double threshold = 0.0001);

private:
    double calcNewPosition(
        double & delta,
        double original,
        double smoothed,
        double prev,
        double next,
        double update_weight,
        double smooth_weight);
};

} // namespace viro_nav

#endif // VIRO_PLANNER__PATH_SMOOTHER_HPP_