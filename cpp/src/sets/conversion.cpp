#include "cr_reach_flow/sets/conversion.hpp"

using namespace reach_flow::sets;

polygon_type conversion::convert_to_ccs(const polygon_type &polygon,
                                        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs) {
    geometry::EigenPolyline outer_polyline;
    for (const auto &vertex : polygon.outer()) {
        if (ccs->cartesianPointInProjectionDomain(vertex.x(), vertex.y())) {
            outer_polyline.emplace_back(vertex.x(), vertex.y());
        }
    }
    // TODO: see environment-model#140, commonroad-clcs#21
    auto ccs_polyline = ccs->convertListOfPointsToCurvilinearCoords(outer_polyline, 4);
    polygon_type ccs_polygon;
    ccs_polygon.outer().reserve(ccs_polyline.size());
    for (const auto &point : ccs_polyline) {
        ccs_polygon.outer().emplace_back(point.x(), point.y());
    }
    return ccs_polygon;
}

geometry::EigenPolyline conversion::sample_segment(const BoostSegment &segment, double sample_dist) {
    double dx = segment.second.x - segment.first.x;
    double dy = segment.second.y - segment.first.y;
    const double dist = std::sqrt(dx * dx + dy * dy);
    const int sample_num = static_cast<int>(dist / sample_dist);

    double dx_sample = dx / sample_num;
    double dy_sample = dy / sample_num;
    geometry::EigenPolyline sample_points;
    sample_points.reserve(static_cast<size_t>(sample_num + 1));
    sample_points.emplace_back(segment.first.x, segment.first.y);
    for (int i = 1; i < sample_num; i++) {
        Eigen::Vector2d samplePoint{segment.first.x + i * dx_sample, segment.first.y + i * dy_sample};
        sample_points.emplace_back(samplePoint);
    }
    Eigen::Vector2d lastPoint{segment.second.x, segment.second.y};
    sample_points.emplace_back(lastPoint);

    return sample_points;
}

double conversion::align_longitude_with_environment(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                                    double lon) {
    const auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    return lon - lon_correction;
}

double conversion::align_longitude_with_clcs(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                             double lon) {
    const auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    return lon + lon_correction;
}

geometry::EigenPolyline
conversion::convert_rectangle_to_cartesian(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                           const Rectangle &rectangle) {
    const auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    Rectangle rectangle_for_conversion{.x_min = rectangle.x_min + lon_correction,
                                       .y_min = rectangle.y_min,
                                       .x_max = rectangle.x_max + lon_correction,
                                       .y_max = rectangle.y_max};

    // TODO: once `CurvilinearCoordinateSystem` provides a method without computing a triangle mesh, use it instead
    // see commonroad-clcs#21
    std::vector<geometry::EigenPolyline> triangle_mesh;
    auto rect_in_carte_coord = ccs->convertRectangleToCartesianCoords(
        rectangle_for_conversion.x_min, rectangle_for_conversion.x_max, rectangle_for_conversion.y_min,
        rectangle_for_conversion.y_max, triangle_mesh);
    return rect_in_carte_coord;
}

Eigen::Vector2d
conversion::convert_point_to_curvilinear(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                         const Eigen::Vector2d &point, bool check_proj_domain) {
    const auto &point_in_ccs_not_corrected = ccs->convertToCurvilinearCoords(point.x(), point.y(), check_proj_domain);
    auto lon = point_in_ccs_not_corrected.x();
    auto lat = point_in_ccs_not_corrected.y();
    auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    auto lon_corrected = lon - lon_correction;
    return {lon_corrected, lat};
}

Eigen::Vector2d
conversion::convert_point_to_cartesian(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                       const Eigen::Vector2d &point, bool check_proj_domain) {
    auto lon = point.x();
    auto lat = point.y();
    auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    auto lon_corrected = lon + lon_correction;
    return ccs->convertToCartesianCoords(lon_corrected, lat, check_proj_domain);
}

geometry::EigenPolyline
conversion::convert_list_of_points_to_curvilinear(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                                  const geometry::EigenPolyline &points) {
    const geometry::EigenPolyline points_in_ccs_without_correction =
        ccs->convertListOfPointsToCurvilinearCoords(points, num_omp_threads);
    geometry::EigenPolyline points_in_ccs_corrected;
    points_in_ccs_corrected.reserve(points_in_ccs_without_correction.size());
    const auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    std::ranges::transform(points_in_ccs_without_correction, back_inserter(points_in_ccs_corrected),
                           [lon_correction](const auto &point_in_ccs_without_correction) {
                               return Eigen::Vector2d{point_in_ccs_without_correction.x() - lon_correction,
                                                      point_in_ccs_without_correction.y()};
                           });
    return points_in_ccs_corrected;
}

geometry::EigenPolyline
conversion::convert_list_of_points_to_cartesian(const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs,
                                                const geometry::EigenPolyline &points) {
    geometry::EigenPolyline points_in_ccs_for_conversion;
    points_in_ccs_for_conversion.reserve(points.size());
    const auto lon_correction = numAdditionalSegmentsCCS * ccs->eps2();
    std::ranges::transform(points, back_inserter(points_in_ccs_for_conversion),
                           [lon_correction](const auto &point_in_ccs_without_correction) {
                               return Eigen::Vector2d{point_in_ccs_without_correction.x() + lon_correction,
                                                      point_in_ccs_without_correction.y()};
                           });
    return ccs->convertListOfPointsToCartesianCoords(points_in_ccs_for_conversion, num_omp_threads);
}
