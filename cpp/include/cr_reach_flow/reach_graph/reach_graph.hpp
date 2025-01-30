#pragma once

#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/reach_graph/timed_graph.hpp"

#include <ranges>
#include <unordered_map>

namespace reach_flow::reach_graph {
template <typename T> class ReachGraph final : public TimedGraphCRTP<ReachGraph<T>, std::shared_ptr<T>> {
  private:
    using Graph = typename TimedGraphCRTP<ReachGraph, std::shared_ptr<T>>::Graph;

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
        requires(executors::TracksParents<T>);

    /**
     * Return a copy of the graph that only contains nodes that overlap a longitudinal trajectory.
     *
     * @param lon_trajectory The longitudinal trajectory.
     * @return A new graph containing only nodes overlapping with the longitudinal trajectory.
     */
    ReachGraph filter_by_lon_trajectory(const std::unordered_map<int, double> &lon_trajectory) const
        requires(nodes::BaseSetRepresented<T>);
};

template <typename T>
ReachGraph<T> ReachGraph<T>::from_reach_nodes(std::unordered_map<int, std::vector<std::shared_ptr<T>>> nodes_over_time)
    requires(executors::TracksParents<T>)
{
    int initial_time_step;
    int final_time_step;
    if (nodes_over_time.empty()) {
        initial_time_step = std::numeric_limits<int>::max();
        final_time_step = std::numeric_limits<int>::min();
    } else {
        auto [start, stop] = std::ranges::minmax(nodes_over_time | std::views::keys);
        initial_time_step = start;
        final_time_step = stop;
    }

    Graph boost_graph;

    std::unordered_map<int, std::vector<Vertex>> vertices_over_time;
    vertices_over_time.reserve(nodes_over_time.size());
    // Add nodes to the graph
    for (const auto &[time_step, nodes] : nodes_over_time) {
        vertices_over_time[time_step].reserve(nodes.size());
        for (const auto &node : nodes) {
            auto desc = boost::add_vertex({time_step, std::make_shared<T>(*node), false}, boost_graph);
            vertices_over_time.at(time_step).emplace_back(desc);
        }
    }

    // Add edges according to the parent relation
    for (const auto &[time_step, vertices] : vertices_over_time) {
        for (const auto &vertex : vertices) {
            const auto &parents = boost_graph[vertex].node->get_parent_ids();
            if (!parents.empty() && !vertices_over_time.contains(time_step - 1)) {
                throw std::invalid_argument("Parents at initial time step must be empty");
            }
            for (const auto &parent : parents) {
                boost::add_edge(vertices_over_time.at(time_step - 1)[parent], vertex, boost_graph);
            }
        }
    }

    return ReachGraph{boost_graph, initial_time_step, final_time_step};
}

template <typename T>
ReachGraph<T> ReachGraph<T>::filter_by_lon_trajectory(const std::unordered_map<int, double> &lon_trajectory) const
    requires(nodes::BaseSetRepresented<T>)
{
    for (auto i = this->get_initial_time_step(); i <= this->get_final_time_step(); ++i) {
        if (!lon_trajectory.contains(i)) {
            throw std::invalid_argument(
                "The longitudinal trajectory must have a value for each time step in the graph.");
        }
    }

    constexpr double tolerance = 10e-3;
    return this->filter_graph(std::function([this, &lon_trajectory](Vertex vert) {
        const auto &[time_step, node] = this->operator[](vert);
        const auto position_rectangle = node->get_set().position_rectangle();
        const auto lon_point = lon_trajectory.at(time_step);
        return position_rectangle.x_min - tolerance <= lon_point && position_rectangle.x_max + tolerance >= lon_point;
    }));
}

} // namespace reach_flow::reach_graph
