#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

namespace reach_flow::driving_corridor::utility_heuristic::reach_node {
class AreaUtilityBase {
  protected:
    /**
     * Compute the drivable area of the given base set.
     *
     * @param base_set The base set.
     * @return The drivable area of the base set.
     */
    static double compute_area(const sets::BaseSet &base_set);
};

template <nodes::BaseSetRepresented T> class AreaUtility : public ReachNodeUtility<T>, private AreaUtilityBase {
  public:
    /**
     * Compute the drivable area of the given reach node.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step. (irrelevant for this heuristic)
     * @return The drivable area of the reach node.
     */
    double compute_utility(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <nodes::BaseSetRepresented T>
double AreaUtility<T>::compute_utility(const std::shared_ptr<T> &reach_node, int time_step) {
    return compute_area(reach_node->get_set());
}
} // namespace reach_flow::driving_corridor::utility_heuristic::reach_node
