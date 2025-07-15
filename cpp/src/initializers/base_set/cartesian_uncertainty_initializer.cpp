#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"

#include "cr_reach_flow/sets/polygon.hpp"

using namespace reach_flow::initializers::base_set;

using reach_flow::sets::BaseSet;
using reach_flow::sets::ReachPolygon;

reach_flow::sets::BaseSet
CartesianUncertaintyInitializerBase::create_initial_base_set(const State &initial_state) const {
    auto x_pos = initial_state.getXPosition();
    auto y_pos = initial_state.getYPosition();
    auto velocity = initial_state.getVelocity();
    auto orientation = initial_state.getGlobalOrientation();

    auto x_velocity = velocity * std::cos(orientation);
    auto y_velocity = velocity * std::sin(orientation);

    auto x_polygon = ReachPolygon{x_pos - x_pos_uncertainty, x_velocity - x_v_uncertainty, x_pos + x_pos_uncertainty,
                                  x_velocity + x_v_uncertainty};
    auto y_polygon = ReachPolygon{y_pos - y_pos_uncertainty, y_velocity - y_v_uncertainty, y_pos + y_pos_uncertainty,
                                  y_velocity + y_v_uncertainty};

    return BaseSet{std::move(x_polygon), std::move(y_polygon)};
}
