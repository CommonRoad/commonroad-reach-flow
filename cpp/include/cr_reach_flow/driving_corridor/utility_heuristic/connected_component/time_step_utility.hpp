#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"

namespace reach_flow::driving_corridor::utility_heuristic::connected_component {
template <typename T> class TimeStepUtility : public ConnectedComponentUtility<T, int> {
  public:
    /**
     * Return the time progress of the connected component.
     *
     * @param conn_comp The connected component. (irrelevant for this heuristic)
     * @param time_step The current time step.
     * @return The time progress.
     */
    int compute_utility(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override {
        return -time_step;
    }
};
} // namespace reach_flow::driving_corridor::utility_heuristic::connected_component
