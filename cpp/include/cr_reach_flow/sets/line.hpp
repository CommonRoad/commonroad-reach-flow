#pragma once
#include "cr_reach_flow/sets/vertex.hpp"

#include <Eigen/Core>

#include "geometry/clcs_types.h"
#include <boost/geometry/geometries/segment.hpp>

namespace bg = boost::geometry;

namespace reach_flow::sets {

using BoostPolygon = bg::model::polygon<Vertex, false, false>;
using BoostSegment = bg::model::segment<Vertex>;

class Line {
  public:
    Line() : a(1), b(0), c(0) {} // default: x = 0

    /**
     * Creates a line ax + by + c = 0.
     * @param a x coefficient.
     * @param b y coefficient.
     * @param c constant term.
     */
    Line(double a, double b, double c);

    /**
     * Creates a line from a point on it and the normal vector at that point.
     * @param point: A point that the constructed line should go through
     * @param normal: The normal vector at the point. At least one component should be non-negligible.
     */
    Line(Eigen::Vector2d point, Eigen::Vector2d normal);

    // get all parts of the line within the polygon
    std::vector<BoostSegment> get_segments_inside_polygon(const BoostPolygon &polygon) const;

    // get all parts of the line within the polygon surrounded by the given border
    std::vector<BoostSegment> get_segments_inside_polygon_border(const geometry::EigenPolyline &polygon_border) const;

    bg::model::linestring<Vertex> get_intersection_points_with_polygon(const BoostPolygon &polygon) const;

    static constexpr double EPS = 1e-6; // if a coefficient is less than this EPS, it is considered close enough to 0.
    double get_y_from_x(double x) const;
    double get_x_from_y(double y) const;
    bool is_point_on_negative_side(Eigen::Vector2d point) const;

    double get_a() const { return a; }
    double get_b() const { return b; }
    double get_c() const { return c; }

  private:
    double a;
    double b;
    double c;
};

} // namespace reach_flow::sets
