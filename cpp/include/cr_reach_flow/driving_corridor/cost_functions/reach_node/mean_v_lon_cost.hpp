#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"

namespace reach_flow::driving_corridor::cost_functions::reach_node {
class MeanVLonCostBase {
  protected:
    /**
     * Compute the average longitudinal velocity of the base set.
     *
     * @param base_set The base set.
     * @return The average longitudinal velocity.
     */
    static double compute_mean_v_lon(const sets::BaseSet &base_set);
};

template <nodes::concepts::BaseSetRepresented T> class MeanVLonCost : public ReachNodeCost<T>,
                                                                      private MeanVLonCostBase {
  public:
    /**
     * Compute the average longitudinal velocity of the given reach node.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step. (irrelevant for this cost)
     * @return The average longitudinal velocity of the reach node.
     */
    double compute_cost(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <nodes::concepts::BaseSetRepresented T>
double MeanVLonCost<T>::compute_cost(const std::shared_ptr<T> &reach_node, int time_step) {
    return compute_mean_v_lon(reach_node->get_set());
}
} // namespace reach_flow::driving_corridor::cost_functions::reach_node
