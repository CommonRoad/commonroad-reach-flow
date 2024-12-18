#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"

#include <boost/functional/hash.hpp>

#include <memory>
#include <unordered_map>

namespace reach_flow::driving_corridor::utility_heuristic::reach_node {
template <typename T> class CachedUtility : public ReachNodeUtility<T> {
  private:
    const std::shared_ptr<ReachNodeUtility<T>> utility_heuristic;

    using CacheKey = std::tuple<std::shared_ptr<T>, int>;
    std::unordered_map<CacheKey, double, boost::hash<CacheKey>> cache;

  public:
    /**
     * Construct a cached utility configured with the given utility heuristic.
     *
     * @param utility_heuristic The utility heuristic to use.
     */
    explicit CachedUtility(std::shared_ptr<ReachNodeUtility<T>> utility_heuristic)
        : utility_heuristic(std::move(utility_heuristic)) {}

    /**
     * Compute the utility of the given reach node at the current time step according to the lower-level heuristic.
     *
     * If the utility is already cached, no computation is performed and the cached value is returned.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The utility of the reach node according to the utility heuristic.
     */
    double compute_utility(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <typename T> double CachedUtility<T>::compute_utility(const std::shared_ptr<T> &reach_node, int time_step) {
    CacheKey key{reach_node, time_step};
    if (!cache.contains(key)) {
        cache.emplace(key, utility_heuristic->compute_utility(reach_node, time_step));
    }
    return cache.at(key);
}

} // namespace reach_flow::driving_corridor::utility_heuristic::reach_node
