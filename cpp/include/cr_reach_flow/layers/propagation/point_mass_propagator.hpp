#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/propagation/propagatable.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/polygon.hpp"

#include <algorithm>
#include <ranges>
#include <vector>

namespace reach_flow::layers::propagation {
struct PointMassParameters {
    double a_lon_min{-11.5};
    double a_lon_max{11.5};
    double a_lat_min{-2.0};
    double a_lat_max{2.0};

    double v_lon_min{-13.9};
    double v_lon_max{50.8};
    double v_lat_min{-4.0};
    double v_lat_max{4.0};
};

class PointMassPropagatorBase {
  protected:
    reach_flow::sets::Polygon zero_state_lon;
    reach_flow::sets::Polygon zero_state_lat;
    double dt;
    PointMassParameters params;

    static reach_flow::sets::Polygon compute_zero_state_polygon(double dt, double a_min, double a_max);

    static std::tuple<double, double, double> compute_zero_state_halfspace(double dt, double a_min, double a_max,
                                                                           double gamma);

    explicit PointMassPropagatorBase(double dt = 0.1, PointMassParameters const &params = PointMassParameters{});

    void propagate_polygon(reach_flow::sets::Polygon &polygon, bool lateral);
};

template <Propagatable T> class PointMassPropagator : public Layer<T>, private PointMassPropagatorBase {
  public:
    explicit PointMassPropagator(double dt = 0.1, PointMassParameters const &params = PointMassParameters{});

    std::vector<T> process(T &node) override;
};

template <Propagatable T> PointMassPropagator<T>::PointMassPropagator(double dt, PointMassParameters const &params)
    : PointMassPropagatorBase(dt, params) {}

template <Propagatable T> std::vector<T> PointMassPropagator<T>::process(T &node) {
    auto &set = node.get_set();
    propagate_polygon(set.lon_polygon(), false);
    propagate_polygon(set.lat_polygon(), true);
    return {node};
}

template class PointMassPropagator<reach_flow::nodes::SemanticReachNode>;

} // namespace reach_flow::layers::propagation
