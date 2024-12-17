#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node_utility.hpp"

#include <memory>
#include <unordered_map>

namespace reach_flow::driving_corridor {
template <typename T, std::totally_ordered U> class UtilityCache {
  private:
    const std::shared_ptr<utility_heuristic::ReachNodeUtility<T, U>> utility_heuristic;

    using CacheKey = std::tuple<std::shared_ptr<T>, int>;
    std::unordered_map<CacheKey, U, boost::hash<CacheKey>> cache;

  public:
    /**
     * Construct a utility cache configured with the given utility heuristic.
     *
     * @param utility_heuristic The utility heuristic to use.
     */
    explicit UtilityCache(std::shared_ptr<utility_heuristic::ReachNodeUtility<T, U>> utility_heuristic)
        : utility_heuristic(std::move(utility_heuristic)) {}

    /**
     * Get the utility of the given reach node at the current time step.
     *
     * If the utility is not yet cached, it is computed and stored.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The utility of the reach node according to the utility heuristic.
     */
    U get_utility(const std::shared_ptr<T> &reach_node, int time_step);
};

template <typename T, std::totally_ordered U>
U UtilityCache<T, U>::get_utility(const std::shared_ptr<T> &reach_node, int time_step) {
    auto key = std::make_tuple(reach_node, time_step);
    if (!cache.contains(key)) {
        cache.emplace(key, utility_heuristic->compute_utility(*reach_node, time_step));
    }
    return cache.at(key);
}

} // namespace reach_flow::driving_corridor
