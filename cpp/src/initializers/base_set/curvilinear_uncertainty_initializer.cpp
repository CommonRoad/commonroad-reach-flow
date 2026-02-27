#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"

#include "cr_reach_flow/sets/polygon.hpp"

#include <commonroad_cpp/geometry/geometric_operations.h>

using namespace reach_flow::initializers::base_set;

reach_flow::sets::BaseSet
CurvilinearUncertaintyInitializerBase::create_initial_base_set(const State &initial_state) const {
    const auto ccs_pos = ccs->convertToCurvilinearCoords(initial_state.getXPosition(), initial_state.getYPosition());
    const auto lon_pos = ccs_pos.x();
    const auto lat_pos = ccs_pos.y();

    auto ccs_tangent = ccs->tangent(lon_pos);
    const auto ccs_orientation = std::atan2(ccs_tangent.y(), ccs_tangent.x());
    const auto theta =
        geometric_operations::subtractOrientations(initial_state.getGlobalOrientation(), ccs_orientation);

    const auto velocity = initial_state.getVelocity();
    const auto lon_velocity = velocity * std::cos(theta);
    const auto lat_velocity = velocity * std::sin(theta);

    auto lon_polygon = sets::ReachPolygon{lon_pos - x_pos_uncertainty, lon_velocity - x_v_uncertainty,
                                          lon_pos + x_pos_uncertainty, lon_velocity + x_v_uncertainty};
    auto lat_polygon = sets::ReachPolygon{lat_pos - y_pos_uncertainty, lat_velocity - y_v_uncertainty,
                                          lat_pos + y_pos_uncertainty, lat_velocity + y_v_uncertainty};

    return sets::BaseSet{std::move(lon_polygon), std::move(lat_polygon)};
}
