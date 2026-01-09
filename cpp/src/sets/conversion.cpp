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
    double dx = segment.second.x - segment.first.x;
    double dy = segment.second.y - segment.first.y;
    const double dist = std::sqrt(dx * dx + dy * dy);
    const size_t sample_num = static_cast<size_t>(dist / sample_dist);

    double dx_sample = dx / sample_num;
    double dy_sample = dy / sample_num;
    geometry::EigenPolyline sample_points;
    sample_points.reserve(sample_num + 1);
    for (size_t i = 0; i < sample_num; i++) {
        Eigen::Vector2d samplePoint{segment.first.x + i * dx_sample, segment.first.y + i * dy_sample};
        sample_points.emplace_back(samplePoint);
    }
    Eigen::Vector2d lastPoint{segment.second.x, segment.second.y};
    sample_points.emplace_back(lastPoint);

    return ccs->convertListOfPointsToCurvilinearCoords(sample_points, 4);
}
