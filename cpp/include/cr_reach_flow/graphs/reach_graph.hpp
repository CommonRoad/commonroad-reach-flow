#pragma once

#include "cr_reach_flow/graphs/timed_graph.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/nodes/concepts/tracks_parents.hpp"

#include <unordered_map>

namespace reach_flow::graphs {
template <typename T> class ReachGraph final : public TimedGraphCRTP<ReachGraph<T>, std::shared_ptr<T>> {
  public:
    using Vertex = typename TimedGraphCRTP<ReachGraph, std::shared_ptr<T>>::Vertex;

    using TimedGraphCRTP<ReachGraph, std::shared_ptr<T>>::TimedGraphCRTP;

    /**
     * Create a reachability graph from a map of reach nodes over time.
     *
     * @param nodes_over_time A map of time steps to the reach nodes representing the reachable set at that time step.
     * @return The reachability graph.
     */
    static ReachGraph from_reach_nodes(std::unordered_map<int, std::vector<std::shared_ptr<T>>> nodes_over_time)
        requires(nodes::concepts::TracksParents<T>);

    /**
     * Return a copy of the graph that only contains nodes that overlap a longitudinal trajectory.
     *
     * @param lon_trajectory The longitudinal trajectory.
     * @return A new graph containing only nodes overlapping with the longitudinal trajectory.
     */
    ReachGraph filter_by_lon_trajectory(const std::unordered_map<int, double> &lon_trajectory) const
        requires(nodes::concepts::BaseSetRepresented<T>);
};

template <typename T>
ReachGraph<T> ReachGraph<T>::from_reach_nodes(std::unordered_map<int, std::vector<std::shared_ptr<T>>> nodes_over_time)
    requires(nodes::concepts::TracksParents<T>)
{
    ReachGraph reach_graph{};

    std::unordered_map<int, std::vector<Vertex>> vertices_over_time;
    vertices_over_time.reserve(nodes_over_time.size());
    // Add nodes to the graph
    for (auto &[time_step, nodes] : nodes_over_time) {
        vertices_over_time[time_step] = reach_graph.add_nodes(time_step, std::move(nodes));
    }

    // Add edges according to the parent relation
    for (const auto &[time_step, vertices] : vertices_over_time) {
        for (const auto &vertex : vertices) {
            const auto &parents = reach_graph[vertex].data->get_parent_ids();
            if (!parents.empty() && !vertices_over_time.contains(time_step - 1)) {
                throw std::invalid_argument("Parents at initial time step must be empty");
            }
            for (const auto &parent : parents) {
                reach_graph.add_edge(vertices_over_time.at(time_step - 1)[parent], vertex);
            }
        }
    }

    return reach_graph;
}

template <typename T>
ReachGraph<T> ReachGraph<T>::filter_by_lon_trajectory(const std::unordered_map<int, double> &lon_trajectory) const
    requires(nodes::concepts::BaseSetRepresented<T>)
{
    for (auto i = this->get_initial_time_step(); i <= this->get_final_time_step(); ++i) {
        if (!lon_trajectory.contains(i)) {
            throw std::invalid_argument(
                "The longitudinal trajectory must have a value for each time step in the graph.");
        }
    }

    constexpr double tolerance = 10e-3;
    return this->filter_graph(std::function([this, &lon_trajectory](Vertex vert) {
        const auto &timed_node = this->get_timed_node(vert);
        const auto position_rectangle = timed_node.data->get_set().position_rectangle();
        const auto lon_point = lon_trajectory.at(timed_node.time_step);
        return position_rectangle.x_min - tolerance <= lon_point && position_rectangle.x_max + tolerance >= lon_point;
    }));
}

} // namespace reach_flow::graphs
