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

geometry::EigenPolyline convert_line_to_ccs(Line line, double sampleDist,
                                            const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs) {
    auto proj_domain_border = ccs->projectionDomainBorder();
    BoostSegment segment_crossing_proj_domain = line.get_segment_crossing_polygon_border(proj_domain_border);

    double dx = segment_crossing_proj_domain.first.x - segment_crossing_proj_domain.second.x;
    double dy = segment_crossing_proj_domain.first.y - segment_crossing_proj_domain.second.y;
    const double dist = std::sqrt(dx * dx + dy * dy);
    const int sampleNum = static_cast<int>(sampleDist / dist) + 1;

    geometry::EigenPolyline samplePoints;
    samplePoints.reserve(sampleNum + 1);
    for (int i = 0; i < sampleNum; i++) {
        Eigen::Vector2d samplePoint{segment_crossing_proj_domain.first.x + i * dx,
                                    segment_crossing_proj_domain.first.y + i * dy};
        samplePoints.emplace_back(samplePoint);
    }
    if (samplePoints.back().x() != segment_crossing_proj_domain.second.x ||
        samplePoints.back().y() != segment_crossing_proj_domain.second.y) {
        Eigen::Vector2d lastPoint{segment_crossing_proj_domain.second.x, segment_crossing_proj_domain.second.y};
        samplePoints.emplace_back(lastPoint);
    }

    return ccs->convertListOfPointsToCurvilinearCoords(samplePoints, 4);
}
