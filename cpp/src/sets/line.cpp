#include "cr_reach_flow/sets/line.hpp"

#include <algorithm>
#include <utility>

using namespace reach_flow::sets;

Line::Line(double a, double b, double c) : a(a), b(b), c(c) {
    // TODO: consider cases where a, b, c are all very small...
    if (std::abs(a) < EPS && std::abs(b) < EPS) {
        throw std::invalid_argument("Line: invalid coefficients (a and b are both zero).");
    }
}

Line::Line(Eigen::Vector2d point, Eigen::Vector2d normal) {
    // the vector ((x, y) - point) is vertical to the vector normal
    // iff dot product of (x - point.x, y - point.y) and normal is equal to 0
    // iff normal.x * (x - point.x) + normal.y * (y - point.y) = 0
    // iff normal.x * x + normal.y * y - (normal.x * point.x + normal.y * point.y) = 0
    a = normal.x();
    b = normal.y();
    c = -(normal.x() * point.x() + normal.y() * point.y());
}

double Line::get_y_from_x(double x) const {
    // ax + by + c = 0
    // y = (-c - ax) / b
    if (abs(b) < EPS) {
        return 0;
    }
    return (-c - a * x) / b;
}

double Line::get_x_from_y(double y) const {
    // ax + by + c = 0
    // x = (-c - by) / a
    if (abs(a) < EPS) {
        return 0;
    }
    return (-c - b * y) / a;
}

bool Line::is_point_on_negative_side(Eigen::Vector2d point) const { return a * point.x() + b * point.y() + c < 0; }

bg::model::linestring<Vertex> Line::get_intersection_points_with_polygon(const BoostPolygon &polygon) const {
    bg::model::linestring<Vertex> intersection_points;
    Vertex p1, p2;
    if (abs(a) <= abs(b)) {
        // the line lies closer to x-axis
        // extreme case: a = 0 ==> the line is parallel to x-axis
        // bound it along x-axis
        double min_x = std::ranges::min(polygon.outer(), {}, &Vertex::x).x;
        double max_x = std::ranges::max(polygon.outer(), {}, &Vertex::x).x;
        p1 = Vertex(min_x, get_y_from_x(min_x));
        p2 = Vertex(max_x, get_y_from_x(max_x));
    } else {
        // the line lies closer to y-axis
        // extreme case: b = 0 ==> the line is parallel to y-axis
        // bound it along y-axis
        double min_y = std::ranges::min(polygon.outer(), {}, &Vertex::y).y;
        double max_y = std::ranges::max(polygon.outer(), {}, &Vertex::y).y;
        p1 = Vertex(get_x_from_y(min_y), min_y);
        p2 = Vertex(get_x_from_y(max_y), max_y);
    }
    const bg::model::linestring<Vertex> segment_crossing_envelope_of_polygon = {p1, p2};

    bg::intersection(polygon, segment_crossing_envelope_of_polygon, intersection_points);
    return intersection_points;
}

std::vector<BoostSegment> Line::get_segments_inside_polygon(const BoostPolygon &polygon) const {
    bg::model::linestring<Vertex> intersection_points_with_polygon = get_intersection_points_with_polygon(polygon);

    std::ranges::sort(intersection_points_with_polygon);
    std::vector<BoostSegment> segments_crossing_polygon;
    segments_crossing_polygon.reserve(intersection_points_with_polygon.size());
    if (intersection_points_with_polygon.empty()) {
        return segments_crossing_polygon;
    }

    bool last_segment_inside = false;
    Vertex p_last = intersection_points_with_polygon[0];
    for (size_t i = 1; i < intersection_points_with_polygon.size(); i++) {
        Vertex p_curr = intersection_points_with_polygon[i];
        if (p_curr != p_last) {
            // checking whether the segment from p_last to p_curr is within the polygon
            // by checking whether its midpoint is within
            Vertex p_mid{(p_curr.x + p_last.x) / 2.0, (p_curr.y + p_last.y) / 2.0};
            bool curr_segment_inside = bg::within(p_mid, polygon);
            if (curr_segment_inside) {
                if (!last_segment_inside || segments_crossing_polygon.empty()) {
                    segments_crossing_polygon.emplace_back(p_last, p_curr);
                } else { // last segment was also inside ==> combine the two segments
                    auto segment = segments_crossing_polygon.back();
                    segments_crossing_polygon.pop_back();
                    segments_crossing_polygon.emplace_back(segment.first, p_curr);
                }
            }
            last_segment_inside = curr_segment_inside;
        }
        p_last = p_curr;
    }
    return segments_crossing_polygon;
}

std::vector<BoostSegment>
Line::get_segments_inside_polygon_border(const geometry::EigenPolyline &polygon_border) const {
    BoostPolygon polygon;
    polygon.outer().reserve(polygon_border.size());
    for (const auto &p : polygon_border) {
        polygon.outer().emplace_back(Vertex{p.x(), p.y()});
    }

    return get_segments_inside_polygon(polygon);
}
