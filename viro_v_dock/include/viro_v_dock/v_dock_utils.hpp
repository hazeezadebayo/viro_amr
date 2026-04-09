#ifndef VIRO_V_DOCK__V_DOCK_UTILS_HPP_
#define VIRO_V_DOCK__V_DOCK_UTILS_HPP_

#include <vector>
#include <cmath>
#include <algorithm>

namespace viro_v_dock {

struct Point {
    double x, y;
    bool operator==(const Point& other) const {
        return std::abs(x - other.x) < 1e-9 && std::abs(y - other.y) < 1e-9;
    }
};

struct Line {
    Point p1, p2;
};

class VDockUtils {
public:
    static double distance(Point a, Point b);
    static double lineLength(Line l);
    static Point lineMiddlePoint(Line l);
    static double angleBetweenTwoLines(Line l1, Line l2);
    
    static std::pair<Point, double> farthestPointToLine(const std::vector<Point>& points, Point a, Point b);
    
    static void split(int recursion, std::vector<Line>& lines, const std::vector<Point>& points, Point a, Point b, double threshold);
};

} // namespace viro_v_dock

#endif // VIRO_V_DOCK__V_DOCK_UTILS_HPP_
