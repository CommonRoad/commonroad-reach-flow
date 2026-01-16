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
 * Sample a segment equidistantly.
 * @param segment The segment.
 * @param sample_dist The distance between adjacent sample points.
 * @return The list of sampled points.
 */
[[nodiscard]] geometry::EigenPolyline sample_segment(const BoostSegment &segment, double sample_dist);
} // namespace reach_flow::sets::conversion
