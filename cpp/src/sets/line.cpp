#include "cr_reach_flow/sets/line.hpp"

#include <algorithm>
#include <utility>

using namespace reach_flow::sets;

Line::Line(double a, double b, double c) : a(a), b(b), c(c) {
    // TODO: check parameter validity, avoid cases 0x + 0y + c = 0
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

bool Line::point_is_on_negative_side(double x, double y) const { return a * x + b * y + c <= 0; }

void Line::get_intersection_points_with_polygon(BoostPolygon polygon,
                                                bg::model::linestring<Vertex> intersection_points) const {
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
        p1 = Vertex(min_y, get_x_from_y(min_y));
        p2 = Vertex(max_y, get_x_from_y(max_y));
    }
    bg::model::linestring<Vertex> segment_crossing_envelope_of_polygon = {p1, p2};

    bg::intersection(polygon, segment_crossing_envelope_of_polygon, intersection_points);
}

BoostSegment Line::get_segment_crossing_polygon(BoostPolygon polygon) {
    bg::model::linestring<Vertex> intersection_points_with_polygon;
    get_intersection_points_with_polygon(std::move(polygon), intersection_points_with_polygon);

    auto minmax = std::ranges::minmax_element(intersection_points_with_polygon, [&](auto const &p1, auto const &p2) {
        return (abs(p1.x - p2.x) < EPS) ? p1.y < p2.y : p1.x < p2.x;
    });

    return BoostSegment{*minmax.min, *minmax.max};
}

BoostSegment Line::get_segment_crossing_polygon_border(const geometry::EigenPolyline &polygon_border) {
    BoostPolygon polygon;
    polygon.outer().reserve(polygon_border.size());
    for (const auto &p : polygon_border) {
        polygon.outer().push_back(Vertex{p.x(), p.y()});
    }

    return get_segment_crossing_polygon(std::move(polygon));
}
