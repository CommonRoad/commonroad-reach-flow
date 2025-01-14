#pragma once

#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"

#include <boost/functional/hash.hpp>

namespace reach_flow::driving_corridor::utility_heuristic {
template <nodes::BaseSetRepresented T> class ReachSetPredictor {
  private:
    using Vertex = typename reach_graph::ReachGraph<T>::Vertex;
    using TimedNode = std::pair<int, std::shared_ptr<T>>;
    using TimedNodeSet = std::unordered_set<TimedNode, boost::hash<TimedNode>>;

    const int time_step_offset;
    const reach_graph::ReachGraph<T> reach_graph_prev_cycle;
    mutable std::unordered_map<Vertex, std::set<Vertex>> reachable_successors;
    mutable std::unordered_map<TimedNode, TimedNodeSet, boost::hash<TimedNode>> cache;

    /**
     * Compute all vertices that can be reached from a given vertex.
     *
     * The result is cached for future calls.
     *
     * @param vertex The source vertex.
     * @return All vertices that are reachable from the source vertex (excluding the source itself).
     */
    std::set<Vertex> get_reachable_successors(const Vertex &vertex) const;

  public:
    /**
     * Construct a reach set predictor for the given time step offset and reach graph of the previous cycle.
     *
     * @param reach_graph_prev_cycle The reach graph of the previous cycle.
     * @param time_step_offset The time step offset.
     */
    explicit ReachSetPredictor(const reach_graph::ReachGraph<T> &reach_graph_prev_cycle, const int time_step_offset = 1)
        : time_step_offset(time_step_offset), reach_graph_prev_cycle(reach_graph_prev_cycle) {}

    /**
     * Estimate the future evolution of a reach node at a given time step.
     *
     * To estimate the future evolution, the predictor considers all reach nodes in the graph of the previous planning
     * cycle that intersect with the given node. Then, it uses the future evolution of these nodes to predict the future
     * evolution of the given node. This is based on the assumption that the reachability graph and the behavior
     * predictions do not change much between planning cycles.
     *
     * @param time_step The current time step.
     * @param reach_node The reach node to predict the future evolution for.
     * @return The predicted future evolution of the reach node.
     */
    TimedNodeSet predict_reach_node_evolution(int time_step, const std::shared_ptr<T> &reach_node) const;
};

template <nodes::BaseSetRepresented T> typename ReachSetPredictor<T>::TimedNodeSet
ReachSetPredictor<T>::predict_reach_node_evolution(int time_step, const std::shared_ptr<T> &reach_node) const {
    auto key = std::make_pair(time_step, reach_node);
    if (cache.contains(key)) {
        return cache.at(key);
    }
    auto candidates = reach_graph_prev_cycle.get_vertices_at_step(time_step + time_step_offset);
    std::unordered_set<std::pair<int, std::shared_ptr<T>>, boost::hash<std::pair<int, std::shared_ptr<T>>>> successors;
    for (const auto &candidate : candidates) {
        // Skip candidates that do not intersect with the reach node
        // We use the interior intersection here to avoid considering nodes that only touch on a boundary
        const auto &candidate_set = reach_graph_prev_cycle[candidate].second->get_set();
        const auto &node_set = reach_node->get_set();
        if (!node_set.lon_polygon().bounding_box().interior_intersects(candidate_set.lon_polygon().bounding_box()) ||
            !node_set.lat_polygon().bounding_box().interior_intersects(candidate_set.lat_polygon().bounding_box())) {
            continue;
        }
        for (const auto &succ : get_reachable_successors(candidate)) {
            successors.emplace(reach_graph_prev_cycle[succ]);
        }
    }
    cache[std::move(key)] = successors;
    return successors;
}

template <nodes::BaseSetRepresented T> std::set<typename ReachSetPredictor<T>::Vertex>
ReachSetPredictor<T>::get_reachable_successors(const Vertex &vertex) const {
    if (reachable_successors.contains(vertex)) {
        return reachable_successors.at(vertex);
    }
    std::set<Vertex> successors;
    for (const auto &succ : reach_graph_prev_cycle.get_successors(vertex)) {
        successors.insert(succ);
        successors.merge(get_reachable_successors(succ));
    }
    reachable_successors[vertex] = successors;
    return successors;
}

} // namespace reach_flow::driving_corridor::utility_heuristic
