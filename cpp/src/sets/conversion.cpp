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
    auto ccs_polyline = ccs->convertListOfPointsToCurvilinearCoords(outer_polyline, 4);
    polygon_type ccs_polygon;
    ccs_polygon.outer().reserve(ccs_polyline.size());
    for (const auto &point : ccs_polyline) {
        ccs_polygon.outer().emplace_back(point.x(), point.y());
    }
    return ccs_polygon;
}

geometry::EigenPolyline
conversion::convert_segment_to_ccs(const BoostSegment &segment, double sample_dist,
                                   const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs) {
    double dx = segment.first.x - segment.second.x;
    double dy = segment.first.y - segment.second.y;
    const double dist = std::sqrt(dx * dx + dy * dy);
    const size_t sample_num = static_cast<size_t>(sample_dist / dist) + 1;

    geometry::EigenPolyline sample_points;
    sample_points.reserve(sample_num + 1);
    for (size_t i = 0; i < sample_num; i++) {
        Eigen::Vector2d samplePoint{segment.first.x + i * dx, segment.first.y + i * dy};
        sample_points.emplace_back(samplePoint);
    }
    if (sample_points.back().x() != segment.second.x || sample_points.back().y() != segment.second.y) {
        Eigen::Vector2d lastPoint{segment.second.x, segment.second.y};
        sample_points.emplace_back(lastPoint);
    }

    return ccs->convertListOfPointsToCurvilinearCoords(sample_points, 4);
}
