#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"

#include <boost/functional/hash.hpp>

#include <memory>
#include <unordered_map>

namespace reach_flow::driving_corridor::cost_functions::reach_node {
template <typename T> class CachedCost : public ReachNodeCost<T> {
  private:
    const std::shared_ptr<ReachNodeCost<T>> cost_functions;

    using CacheKey = std::tuple<std::shared_ptr<T>, int>;
    std::unordered_map<CacheKey, double, boost::hash<CacheKey>> cache;

  public:
    /**
     * Construct a cached cost configured with the given cost function.
     *
     * @param cost_functions The cost function to use.
     */
    explicit CachedCost(std::shared_ptr<ReachNodeCost<T>> cost_functions) : cost_functions(std::move(cost_functions)) {}

    /**
     * Compute the cost of the given reach node at the current time step according to the lower-level cost.
     *
     * If the cost is already cached, no computation is performed and the cached value is returned.
     *
     * @param reach_node The reach node.
     * @param time_step The current time step.
     * @return The cost of the reach node according to the cost function.
     */
    double compute_cost(const std::shared_ptr<T> &reach_node, int time_step) override;
};

template <typename T> double CachedCost<T>::compute_cost(const std::shared_ptr<T> &reach_node, int time_step) {
    CacheKey key{reach_node, time_step};
    if (!cache.contains(key)) {
        cache.emplace(key, cost_functions->compute_cost(reach_node, time_step));
    }
    return cache.at(key);
}

} // namespace reach_flow::driving_corridor::cost_functions::reach_node
