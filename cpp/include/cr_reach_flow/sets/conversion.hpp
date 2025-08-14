#pragma once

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
} // namespace reach_flow::sets::conversion
