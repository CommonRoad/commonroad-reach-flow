#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"

namespace reach_flow::driving_corridor::cost_functions::reach_node {
class AreaCostBase {
  protected:
    /**
     * Compute the drivable area of the given base set.
     *
     * @param base_set The base set.
     * @return The drivable area of the base set.
     */
    static double compute_area(const sets::BaseSet &base_set);
};

template <nodes::concepts::BaseSetRepresented T> class AreaCost : public ReachNodeCost<T>, private AreaCostBase {
  public:
    /**
     * Compute the drivable area of the given reach node.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step. (irrelevant for this cost)
     * @return The drivable area of the reach node.
     */
    double compute_cost(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <nodes::concepts::BaseSetRepresented T>
double AreaCost<T>::compute_cost(const std::shared_ptr<T> &reach_node, int time_step) {
    return compute_area(reach_node->get_set());
}
} // namespace reach_flow::driving_corridor::cost_functions::reach_node
