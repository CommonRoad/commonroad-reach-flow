#pragma once

#include "cr_reach_flow/sets/line.hpp"
#include <commonroad_cpp/geometry/types.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::sets::conversion {
/**
 * Convert a polygon to the given curvilinear coordinate system, filtering out points that are not in the projection
 * domain.
 *
 * @param polygon Polygon to convert (at least one vertex must be in the projection domain).
 * @param ccs The curvilinear coordinate system.
 * @return The converted polygon.
 */
[[nodiscard]] polygon_type convert_to_ccs(const polygon_type &polygon,
                                          const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs);

/**
 * Convert a segment in cartesian coords to the given curvilinear coordinate system,
 * by equidistant sampling it within the projection domain.
 * @param segment The segment.
 * @param sample_dist The distance between adjacent sample points.
 * @param ccs The curvilinear coordinate system.
 * @return The list of converted sample points in curvilinear coords.
 */
[[nodiscard]] geometry::EigenPolyline
convert_segment_to_ccs(const BoostSegment &segment, double sample_dist,
                       const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs);

/**
 * Convert a line in cartesian coords in the form of ax + by = c to the given curvilinear coordinate system,
 * by equidistant sampling it within the projection domain.
 * @param line The line.
 * @param sample_dist The distance between adjacent sample points.
 * @param ccs The curvilinear coordinate system.
 * @return The list of converted sample points in curvilinear coords.
 */
[[nodiscard]] geometry::EigenPolyline
convert_line_to_ccs(const Line &line, double sample_dist,
                    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs);

} // namespace reach_flow::sets::conversion
