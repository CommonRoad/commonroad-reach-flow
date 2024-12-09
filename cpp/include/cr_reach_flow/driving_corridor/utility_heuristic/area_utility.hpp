#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node_utility.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

namespace reach_flow::driving_corridor::utility_heuristic {
class AreaUtilityBase {
  protected:
    /**
     * Compute the drivable area of the given base set.
     *
     * @param base_set The base set.
     * @return The drivable area of the base set.
     */
    static double compute_area(const reach_flow::sets::BaseSet &base_set);
};

template <reach_flow::nodes::BaseSetRepresented T> class AreaUtility : public ReachNodeUtility<T>,
                                                                       private AreaUtilityBase {
  public:
    /**
     * Compute the drivable area of the given reach node.
     *
     * @param reach_node The reach node.
     * @return The drivable area of the reach node.
     */
    double compute_utility(const T &reach_node) const override;
};

template <reach_flow::nodes::BaseSetRepresented T> double AreaUtility<T>::compute_utility(const T &reach_node) const {
    return compute_area(reach_node.get_set());
}
} // namespace reach_flow::driving_corridor::utility_heuristic
