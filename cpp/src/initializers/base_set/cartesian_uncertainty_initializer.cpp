#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"

#include "cr_reach_flow/sets/polygon.hpp"

using namespace reach_flow::initializers::base_set;

using reach_flow::sets::BaseSet;
using reach_flow::sets::Polygon;

CartesianUncertaintyInitializerBase::CartesianUncertaintyInitializerBase(double x_pos_uncertainty,
                                                                         double x_v_uncertainty,
                                                                         double y_pos_uncertainty,
                                                                         double y_v_uncertainty)
    : x_pos_uncertainty(x_pos_uncertainty), x_v_uncertainty(x_v_uncertainty), y_pos_uncertainty(y_pos_uncertainty),
      y_v_uncertainty(y_v_uncertainty) {
    if (x_pos_uncertainty <= 0 || x_v_uncertainty <= 0 || y_pos_uncertainty <= 0 || y_v_uncertainty <= 0) {
        throw std::logic_error("Uncertainty must be larger than 0.");
    }
}

reach_flow::sets::BaseSet
CartesianUncertaintyInitializerBase::create_initial_base_set(const State &initial_state) const {
    auto x_pos = initial_state.getXPosition();
    auto y_pos = initial_state.getYPosition();
    auto velocity = initial_state.getVelocity();
    auto orientation = initial_state.getGlobalOrientation();

    auto x_velocity = velocity * std::cos(orientation);
    auto y_velocity = velocity * std::sin(orientation);

    auto x_polygon = Polygon{x_pos - x_pos_uncertainty, x_velocity - x_v_uncertainty, x_pos + x_pos_uncertainty,
                             x_velocity + x_v_uncertainty};
    auto y_polygon = Polygon{y_pos - y_pos_uncertainty, y_velocity - y_v_uncertainty, y_pos + y_pos_uncertainty,
                             y_velocity + y_v_uncertainty};

    return BaseSet{std::move(x_polygon), std::move(y_polygon)};
}
