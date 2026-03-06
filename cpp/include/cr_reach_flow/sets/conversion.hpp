#pragma once

#include "cr_reach_flow/sets/line.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"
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
 * @return The list of sampled points. Both endpoints of the segment are always included.
 */
[[nodiscard]] geometry::EigenPolyline sample_segment(const BoostSegment &segment, double sample_dist);

/**
 * The following static methods performs conversion between CCS and Cartesian coords, while taking care of
 * the additional segments at the beginning of the reference path of that CCS
 * (methods from `geometry::CurvilinearCoordinateSystem` do not)
 * TODO: see environment-model#140, commonroad-clcs#21
 */

constexpr static size_t numAdditionalSegmentsCCS{3}; // number of additional segments added at beginning to CCS
constexpr static int num_omp_threads{4};
/**
 * TODO: see environment-model#140, commonroad-clcs#21
 * Transforms a rectangle in curvilinear coords to Cartesian coords.
 * @param ccs a curvilinear coordinating system
 * @param rectangle a rectangle given in `ccs`, but x_min and x_max are corrected
 * (i.e., they are longitudinal positions w.r.t. the original reference path, but not the extended one)
 */
[[nodiscard]] geometry::EigenPolyline
convert_rectangle_to_cartesian(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                               const Rectangle &rectangle);

// TODO: see environment-model#140, commonroad-clcs#21
// subtract the longitude of the additional segments
[[nodiscard]] double align_longitude_with_environment(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                                      double lon);

// TODO: see environment-model#140, commonroad-clcs#21
// add the longitude of the additional segments
[[nodiscard]] double align_longitude_with_clcs(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                               double lon);

/**
 * TODO: see environment-model#140, commonroad-clcs#21
 * Transforms a point from Cartesian coords to curvilinear coords. Result is corrected,
 * i.e., the longitudinal coordinate is w.r.t. the original reference path, but not the extended one
 * @param ccs a curvilinear coordinating system
 * @param point a point given in Cartesian coords
 */
[[nodiscard]] Eigen::Vector2d
convert_point_to_curvilinear(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                             const Eigen::Vector2d &point, bool check_proj_domain = true);

/**
 * TODO: see environment-model#140, commonroad-clcs#21
 * Transforms a point from curvilinear coords to Cartesian coords.
 * @param ccs a curvilinear coordinating system
 * @param point a point given in curvilinear coords with longitudinal position corrected,
 * i.e., the longitudinal coordinate is w.r.t. the original reference path, but not the extended one
 */
[[nodiscard]] Eigen::Vector2d
convert_point_to_cartesian(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                           const Eigen::Vector2d &point, bool check_proj_domain = true);

/**
 * TODO: see environment-model#140, commonroad-clcs#21
 * Transforms a list of point points from Cartesian coords to curvilinear coords. Results are corrected,
 * i.e., the longitudinal coordinates are w.r.t. the original reference path, but not the extended one
 * @param ccs a curvilinear coordinating system
 * @param points a list of points given in Cartesian coords
 */
[[nodiscard]] geometry::EigenPolyline
convert_list_of_points_to_curvilinear(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                      const geometry::EigenPolyline &points);

/**
 * TODO: see environment-model#140, commonroad-clcs#21
 * Transforms a list of points from curvilinear coords to Cartesian coords.
 * @param ccs a curvilinear coordinating system
 * @param points a list of points given in curvilinear coords with longitudinal position corrected,
 * i.e., the longitudinal coordinate is w.r.t. the original reference path, but not the extended one
 */
[[nodiscard]] geometry::EigenPolyline
convert_list_of_points_to_cartesian(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                    const geometry::EigenPolyline &points);
} // namespace reach_flow::sets::conversion
