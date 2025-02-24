#pragma once

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/graphs/reach_graph.hpp"
#include "cr_reach_flow/graphs/timed_graph.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"

#include <ranges>
#include <unordered_set>

namespace reach_flow::graphs {
template <typename T> class ComponentGraph final
    : public TimedGraphCRTP<ComponentGraph<T>, std::unordered_set<typename ReachGraph<T>::Vertex>> {
  public:
    using ReachGraphVertex = typename ReachGraph<T>::Vertex;
    using ConnectedComponent = std::unordered_set<ReachGraphVertex>;
    using Vertex = typename TimedGraphCRTP<ComponentGraph, ConnectedComponent>::Vertex;

  private:
    const ReachGraph<T> reach_graph;

    /**
     * Recursively find all paths from the given parent vertex to the initial time step and add them to this graph.
     *
     * Connected components identified along the path will be added as vertices in the component graph.
     *
     * @param time_step The time step to consider next.
     * @param parent_vertex The parent vertex.
     */
    void find_paths(int time_step, Vertex parent_vertex);

    /**
     * Determine the connected components among the given vertices.
     *
     * @param vertices The vertices to consider.
     * @return The connected components.
     */
    std::vector<ConnectedComponent> connected_components(const std::vector<ReachGraphVertex> &vertices) const;

    using TimedGraphCRTP<ComponentGraph, ConnectedComponent>::TimedGraphCRTP;

  public:
    /**
     * Construct a component graph from a reachability graph.
     *
     * The implementation follows Algorithm 2 from Manzinger et al. (2021).
     *
     * @param reach_graph The reachability graph.
     */
    explicit ComponentGraph(ReachGraph<T> reach_graph);

    /**
     * Get the underlying reachability graph.
     *
     * @return An immutable reference to the reachability graph.
     */
    const ReachGraph<T> &get_reach_graph() const { return reach_graph; }
};

template <typename T> ComponentGraph<T>::ComponentGraph(ReachGraph<T> reach_graph)
    : TimedGraphCRTP<ComponentGraph, std::unordered_set<ReachGraphVertex>>(reach_graph.get_initial_time_step(),
                                                                           reach_graph.get_final_time_step()),
      reach_graph(std::move(reach_graph)) {
    auto final_step = this->get_final_time_step();
    for (auto &conn_comp : connected_components(this->reach_graph.get_vertices_at_step(final_step))) {
        auto new_vertex = this->add_node_unchecked(final_step, std::move(conn_comp));
        find_paths(final_step - 1, new_vertex);
    }
}

template <typename T> void ComponentGraph<T>::find_paths(int time_step, Vertex parent_vertex) {
    if (time_step < this->get_initial_time_step()) {
        return;
    }

    // Determine the predecessors of each vertex in the connected component
    std::vector<ReachGraphVertex> predecessors;
    for (const auto &vertex : this->get_timed_node(parent_vertex).second) {
        auto pred = reach_graph.get_predecessors(vertex);
        std::ranges::move(pred, std::back_inserter(predecessors));
    }

    const auto &components_in_graph = this->get_vertices_at_step(time_step);

    // Compute the connected components of the predecessors and explore them recursively
    for (auto &conn_comp : connected_components(predecessors)) {
        auto it = std::ranges::find_if(components_in_graph, [this, &conn_comp](const auto &vertex) {
            return this->get_timed_node(vertex).second == conn_comp;
        });
        if (it != components_in_graph.end()) {
            // The connected component is already in the graph, so we just need to add an edge
            // Recursion is not necessary, since we already did that the first time we encountered this component
            this->add_edge(*it, parent_vertex);
        } else {
            // The connected component is not in the graph, so we need to add it and explore its predecessors
            auto new_vertex = this->add_node_unchecked(time_step, std::move(conn_comp));
            this->add_edge(new_vertex, parent_vertex);
            find_paths(time_step - 1, new_vertex);
        }
    }
}

template <typename T> std::vector<typename ComponentGraph<T>::ConnectedComponent>
ComponentGraph<T>::connected_components(const std::vector<ReachGraphVertex> &vertices) const {
    // Compute the connected components of the associated drivable area
    auto reach_nodes =
        vertices | std::views::transform([this](const auto &vertex) { return reach_graph[vertex].second; });
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(
        {reach_nodes.begin(), reach_nodes.end()});

    // Map the connected components back to the vertices
    auto vertex_conn_comps =
        conn_comps | std::views::transform([&vertices](const auto &conn_comp) {
            auto vertex_set = conn_comp | std::views::transform([&vertices](const auto &idx) { return vertices[idx]; });
            return ConnectedComponent{vertex_set.begin(), vertex_set.end()};
        });

    return {vertex_conn_comps.begin(), vertex_conn_comps.end()};
}

} // namespace reach_flow::graphs
