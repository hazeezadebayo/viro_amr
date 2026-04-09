#include "viro_planner/path_smoother.hpp"
#include <cmath>
#include <algorithm>

namespace viro_nav {

nav_msgs::msg::Path PathSmoother::smoothPath(
    const nav_msgs::msg::Path & path,
    double update_weight,
    double smooth_weight,
    double threshold)
{
    if (path.poses.empty()) return path;

    nav_msgs::msg::Path new_path = path;
    double delta = threshold + 1.0; // force loop entry

    // Iterative smoothing
    while (delta >= threshold) {
        delta = 0.0;
        for (size_t i = 1; i < new_path.poses.size() - 1; ++i) {
            auto & p = new_path.poses[i].pose.position;
            double x = calcNewPosition(delta, path.poses[i].pose.position.x, p.x,
                                       new_path.poses[i - 1].pose.position.x,
                                       new_path.poses[i + 1].pose.position.x,
                                       update_weight, smooth_weight);
            double y = calcNewPosition(delta, path.poses[i].pose.position.y, p.y,
                                       new_path.poses[i - 1].pose.position.y,
                                       new_path.poses[i + 1].pose.position.y,
                                       update_weight, smooth_weight);
            p.x = x;
            p.y = y;
        }
    }

    return new_path;
}

double PathSmoother::calcNewPosition(
    double & delta, double original, double smoothed, double prev, double next,
    double update_weight, double smooth_weight)
{
    double before = smoothed;
    smoothed += update_weight * (original - smoothed) + smooth_weight * (next + prev - 2.0 * smoothed);
    delta += std::abs(smoothed - before);
    return smoothed;
}

} // namespace viro_nav