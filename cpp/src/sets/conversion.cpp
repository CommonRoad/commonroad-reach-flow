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
