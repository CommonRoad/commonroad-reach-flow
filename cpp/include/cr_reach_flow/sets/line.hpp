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
    /**
     * Creates a line ax + by + c = 0.
     * @param a x coefficient.
     * @param b y coefficient.
     * @param c constant term.
     */
    Line(double a, double b, double c);

    // get a segment that contains all parts of the line within the polygon
    std::vector<BoostSegment> get_segment_crossing_polygon(const BoostPolygon &polygon) const;
    std::vector<BoostSegment> get_segment_crossing_polygon_border(const geometry::EigenPolyline &polygon_border) const;
    static constexpr double EPS = 1e-6; // if a coefficient is less than this EPS, it is considered close enough to 0.
    double get_y_from_x(double x) const;
    double get_x_from_y(double y) const;
    bool point_is_on_negative_side(double x, double y) const;

  private:
    double a;
    double b;
    double c;

    void get_intersection_points_with_polygon(const BoostPolygon &polygon,
                                              bg::model::linestring<Vertex> out_intersection_points) const;
};

} // namespace reach_flow::sets
