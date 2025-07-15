#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"

#include <cmath>

using namespace reach_flow::layers::propagation;

PointMassPropagatorBase::PointMassPropagatorBase(double dt, const PointMassParameters &params)
    : zero_state_lon(compute_zero_state_polygon(dt, params.a_lon_min, params.a_lon_max)),
      zero_state_lat(compute_zero_state_polygon(dt, params.a_lat_min, params.a_lat_max)), dt(dt), params(params) {}

reach_flow::sets::ReachPolygon PointMassPropagatorBase::compute_zero_state_polygon(double dt, double a_min,
                                                                                   double a_max) {
    reach_flow::sets::ReachPolygon polygon{0.5 * a_min * pow(dt, 2), a_min * dt, 0.5 * a_max * pow(dt, 2), a_max * dt};

    for (auto gamma : {0.0, 0.5, 1.0}) {
        // Upper half-space
        auto [a, b, c] = compute_zero_state_halfspace(dt, a_min, a_max, gamma);
        polygon.intersect_halfspace(a, b, c);

        // Lower half-space
        // if the accelerations were swapped, this would be the upper half-space, so we can reuse the method here
        auto [d, e, f] = compute_zero_state_halfspace(dt, a_max, a_min, gamma);
        polygon.intersect_halfspace(d, e, f);
    }
    polygon.convexify();

    return polygon;
}

std::tuple<double, double, double>
PointMassPropagatorBase::compute_zero_state_halfspace(double dt, double a_first, double a_second, double gamma) {
    auto x = a_second * pow(dt, 2) * (0.5 - gamma + 0.5 * pow(gamma, 2)) +
             a_first * pow(dt, 2) * (gamma - 0.5 * pow(gamma, 2));
    auto v = a_first * gamma * dt + a_second * dt * (1 - gamma);
    auto dx = a_second * pow(dt, 2) * (-1 + gamma) + a_first * pow(dt, 2) * (1 - gamma);
    auto dv = a_first * dt - a_second * dt;

    return {dv, -dx, dv * x - dx * v};
}

void PointMassPropagatorBase::propagate_polygon(reach_flow::sets::ReachPolygon &polygon, bool lateral) {
    auto v_min = lateral ? params.v_lat_min : params.v_lon_min;
    auto v_max = lateral ? params.v_lat_max : params.v_lon_max;
    auto &zero_state = lateral ? zero_state_lat : zero_state_lon;

    polygon.linear_mapping(1, dt, 0, 1);
    polygon.convexify();
    polygon.minkowski_sum(zero_state);
    polygon.intersect_halfspace(0, 1, v_max);
    polygon.intersect_halfspace(0, -1, -v_min);
}
