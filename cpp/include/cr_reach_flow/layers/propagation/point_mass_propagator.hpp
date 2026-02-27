#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/concepts/propagatable.hpp"
#include "cr_reach_flow/sets/polygon.hpp"

#include <vector>

namespace reach_flow::layers::propagation {
struct PointMassParameters {
    double a_lon_min{-10.0};
    double a_lon_max{11.5};
    double a_lat_min{-2.0};
    double a_lat_max{2.0};

    double v_lon_min{-13.9};
    double v_lon_max{50.8};
    double v_lat_min{-4.0};
    double v_lat_max{4.0};
};

class PointMassPropagatorBase {
  private:
    sets::ReachPolygon zero_state_lon;
    sets::ReachPolygon zero_state_lat;
    double dt;
    PointMassParameters params;

    /**
     * Compute a polygon overapproximating the zero state response for the given minimal and maximal acceleration.
     *
     * @param dt The time step size.
     * @param a_min The minimal acceleration.
     * @param a_max The maximal acceleration.
     * @return Polygon overapproximating the zero state response.
     */
    static sets::ReachPolygon compute_zero_state_polygon(double dt, double a_min, double a_max);

    /**
     * Compute the half-space ax + by <= c for the zero state response of a bang-bang controller with the given
     * parameters. First, a_first is applied until switching time dt * gamma, then a_second is applied until dt.
     *
     * See also Appendix A of "Using Reachable Sets for Trajectory Planning of Automated Vehicles" by Manzinger et al.
     *
     * @param dt The time step size.
     * @param a_first The minimal acceleration.
     * @param a_second The maximal acceleration.
     * @param gamma The switching time of the bang-bang control.
     * @return Half-space parameters a, b, and c.
     */
    static std::tuple<double, double, double> compute_zero_state_halfspace(double dt, double a_first, double a_second,
                                                                           double gamma);

  public:
    /**
     * Create a point mass propagator layer with the given time step size and parameters.
     *
     * @param dt The time step size.
     * @param params The parameters of the point-mass model (maximal/minimal longitudinal/lateral accelerations and
     * velocities).
     */
    explicit PointMassPropagatorBase(double dt = 0.1, PointMassParameters const &params = PointMassParameters{});

    /**
     * Propagate the given polygon using the point mass model.
     *
     * The polygon will be modified in place.
     *
     * @param polygon The polygon to propagate.
     * @param lateral Propagate in the lateral direction if true, otherwise in the longitudinal direction.
     */
    void propagate_polygon(sets::ReachPolygon &polygon, bool lateral);
};

template <nodes::concepts::Propagatable T> class PointMassPropagator : public Layer<T>,
                                                                       private PointMassPropagatorBase {
  public:
    explicit PointMassPropagator(double dt = 0.1, PointMassParameters const &params = PointMassParameters{});

    /**
     * Propagate the given node using the point mass model.
     *
     * @param node The node to propagate.
     * @param initialize If true, propagation is skipped and the node is returned unchanged.
     * @return Vector containing the propagated node (size will always be 1).
     */
    std::vector<T> process(T &node, bool initialize = false);
    // Conform to layer interface
    std::vector<T> process([[maybe_unused]] int time_step, T &node, bool initialize = false) override {
        return process(node, initialize);
    }
};

template <nodes::concepts::Propagatable T>
PointMassPropagator<T>::PointMassPropagator(double dt, PointMassParameters const &params)
    : PointMassPropagatorBase(dt, params) {}

template <nodes::concepts::Propagatable T> std::vector<T> PointMassPropagator<T>::process(T &node, bool initialize) {
    if (initialize) {
        // The reach nodes of the initial time step should not be propagated
        return {std::move(node)};
    }

    auto &set = node.get_set();
    propagate_polygon(set.lon_polygon(), false);
    propagate_polygon(set.lat_polygon(), true);
    return {std::move(node)};
}

} // namespace reach_flow::layers::propagation
