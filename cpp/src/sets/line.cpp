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

std::vector<BoostSegment> Line::get_segments_inside_polygon(BoostPolygon &polygon) const {
    using BoostLinestring = bg::model::linestring<Vertex>;
    using BoostMultiLinestring = bg::model::multi_linestring<BoostLinestring>;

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
    const BoostLinestring segment_crossing_envelope_of_polygon = {p1, p2};

    bg::correct(polygon); // corrects orientation of polygon
    BoostMultiLinestring intersections;
    bg::intersection(polygon, segment_crossing_envelope_of_polygon, intersections);

    std::vector<BoostSegment> result;
    result.reserve(intersections.size());
    for (const auto &linestring : intersections) {
        result.emplace_back(linestring.front(), linestring.back());
    }
    return result;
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
