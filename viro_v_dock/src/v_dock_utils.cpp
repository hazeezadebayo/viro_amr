#include "viro_v_dock/v_dock_utils.hpp"

namespace viro_v_dock {

double VDockUtils::distance(Point a, Point b) {
    return std::sqrt(std::pow(b.x - a.x, 2) + std::pow(b.y - a.y, 2));
}

double VDockUtils::lineLength(Line l) {
    return distance(l.p1, l.p2);
}

Point VDockUtils::lineMiddlePoint(Line l) {
    return {(l.p1.x + l.p2.x) / 2.0, (l.p1.y + l.p2.y) / 2.0};
}

double VDockUtils::angleBetweenTwoLines(Line l1, Line l2) {
    double dx1 = l1.p2.x - l1.p1.x;
    double dy1 = l1.p2.y - l1.p1.y;
    double dx2 = l2.p2.x - l2.p1.x;
    double dy2 = l2.p2.y - l2.p1.y;
    
    double dot = dx1 * dx2 + dy1 * dy2;
    double len1 = lineLength(l1);
    double len2 = lineLength(l2);
    
    if (len1 < 1e-9 || len2 < 1e-9) return 0.0;
    
    double val = dot / (len1 * len2);
    val = std::max(-1.0, std::min(1.0, val));
    return std::acos(val) * 180.0 / M_PI;
}

std::pair<Point, double> VDockUtils::farthestPointToLine(const std::vector<Point>& points, Point a, Point b) {
    double max_dist = 0.0;
    Point farthest_point = {0, 0};
    
    for (const auto& p : points) {
        if (p == a || p == b) continue;
        
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double l2 = dx * dx + dy * dy;
        
        if (l2 == 0.0) continue;
        
        double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2;
        if (t < 0.0 || t > 1.0) continue;
        
        double dist = std::sqrt(std::pow(p.x - (a.x + t * dx), 2) + std::pow(p.y - (a.y + t * dy), 2));
        if (dist > max_dist) {
            max_dist = dist;
            farthest_point = p;
        }
    }
    return {farthest_point, max_dist};
}

void VDockUtils::split(int recursion, std::vector<Line>& lines, const std::vector<Point>& points, Point a, Point b, double threshold) {
    auto result = farthestPointToLine(points, a, b);
    Point farthest_point = result.first;
    double max_dist = result.second;
    
    if (max_dist > threshold && recursion < 5) {
        split(recursion + 1, lines, points, farthest_point, a, threshold);
        split(recursion + 1, lines, points, farthest_point, b, threshold);
    } else {
        lines.push_back({a, b});
    }
}

} // namespace viro_v_dock
