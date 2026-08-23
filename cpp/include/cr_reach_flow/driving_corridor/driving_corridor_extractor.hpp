#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/cost_factory.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/graphs/component_graph.hpp"

#include <boost/polygon/polygon.hpp>

#include <concepts>
#include <ranges>
#include <unordered_set>
#include <vector>

namespace reach_flow::driving_corridor {
template <typename T> class DrivingCorridorExtractor {
  private:
    using CompVertex = typename graphs::ComponentGraph<T>::Vertex;
    using ConnectedComponent = typename graphs::ComponentGraph<T>::ConnectedComponent;
    using CostPtr = std::shared_ptr<cost_functions::connected_component::ConnectedComponentCost<T, double>>;
    using CostFactory = cost_functions::CostFactory<T>;

    const CostPtr cost_function;

    /**
     * Get the cost of a set of vertices (connected component) at the current time step.
     *
     * @param reach_graph The reachability graph.
     * @param conn_comp A connected component represented by a set of vertices of the reachability graph.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    double get_connected_component_cost(const graphs::ReachGraph<T> &reach_graph, const ConnectedComponent &conn_comp,
                                        int time_step) const;

    /**
     * Create the default drivability cost (negative exponential sum of drivable area).
     *
     * @return The default drivability cost.
     */
    static CostPtr make_default_drivability_cost() { return CostFactory::make_area_cost(); }

    /**
     * Filter the component graph to only contain the given vertices and return the underlying reachability graph.
     *
     * @param comp_graph The component graph.
     * @param vertices The vertices to keep.
     * @return The reachability graph containing only those vertices contained in the filtered component graph.
     */
    static graphs::ReachGraph<T> reach_graph_from_comp_vertices(const graphs::ComponentGraph<T> &comp_graph,
                                                                const std::vector<CompVertex> &vertices) {
        std::unordered_set<typename graphs::ReachGraph<T>::Vertex> reach_vertices;
        for (const auto &vertex : vertices) {
            reach_vertices.insert(comp_graph[vertex].data.begin(), comp_graph[vertex].data.end());
        }
        return comp_graph.get_reach_graph().filter_by_vertices(reach_vertices);
    }

  public:
    /**
     * Create a driving corridor extractor using the given cost function.
     *
     * @param cost_function Optional cost function to determine the suitability of a connected component for motion
     *      planning. If this is std::nullopt, we use the negative exponential sum of the drivable area by default.
     */
    explicit DrivingCorridorExtractor(std::optional<CostPtr> cost_function = std::nullopt)
        : cost_function(std::move(cost_function.value_or(make_default_drivability_cost()))) {}

    /**
     * Extract driving corridors from the given component graph.
     *
     * We prioritize the corridors with the lowest cost according to the given cost function.
     *
     * @param component_graph The component graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors ordered by increasing cost.
     */
    std::vector<DrivingCorridor<T>> extract(const graphs::ComponentGraph<T> &component_graph,
                                            int max_corridors = std::numeric_limits<int>::max());

    /**
     * Extract driving corridors from the given component graph and determine their cost.
     *
     * We prioritize the corridors with the lowest cost according to the given cost function.
     *
     * @param component_graph The component graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors with costs.
     */
    std::vector<std::pair<DrivingCorridor<T>, double>>
    extract_with_costs(const graphs::ComponentGraph<T> &component_graph,
                       int max_corridors = std::numeric_limits<int>::max());
};

template <typename T> std::vector<DrivingCorridor<T>>
DrivingCorridorExtractor<T>::extract(const graphs::ComponentGraph<T> &component_graph, const int max_corridors) {
    auto corridors_with_costs = extract_with_costs(component_graph, max_corridors);

    // Remove cost values
    std::vector<DrivingCorridor<T>> without_costs;
    without_costs.reserve(corridors_with_costs.size());
    for (auto &[corridor, _] : corridors_with_costs) {
        without_costs.emplace_back(std::move(corridor));
    }
    return without_costs;
}

template <typename T> std::vector<std::pair<DrivingCorridor<T>, double>>
DrivingCorridorExtractor<T>::extract_with_costs(const graphs::ComponentGraph<T> &component_graph,
                                                const int max_corridors) {
    const auto final_step = component_graph.get_final_time_step();
    auto goal_test = [&component_graph, &final_step](const auto &vertex) {
        return component_graph[vertex].time_step == final_step;
    };

    std::unordered_map<CompVertex, double> vertex_cost_cache;
    auto vertex_cost = [this, &component_graph, &vertex_cost_cache](const auto &vertex) {
        if (!vertex_cost_cache.contains(vertex)) {
            const auto &timed_node = component_graph[vertex];
            vertex_cost_cache[vertex] =
                get_connected_component_cost(component_graph.get_reach_graph(), timed_node.data, timed_node.time_step);
        }
        return vertex_cost_cache[vertex];
    };

    auto sources = component_graph.get_vertices_at_step(component_graph.get_initial_time_step());

    auto shortest_paths = component_graph.k_shortest_paths(std::move(sources), max_corridors, goal_test, vertex_cost);

    // Convert to actual driving corridors by extracting the corresponding subgraph from the reachability graph
    std::vector<std::pair<DrivingCorridor<T>, double>> driving_corridors;
    driving_corridors.reserve(shortest_paths.size());
    for (const auto &[path, cost] : shortest_paths) {
        driving_corridors.emplace_back(reach_graph_from_comp_vertices(component_graph, path), cost);
    }
    return driving_corridors;
}

template <typename T>
double DrivingCorridorExtractor<T>::get_connected_component_cost(const graphs::ReachGraph<T> &reach_graph,
                                                                 const ConnectedComponent &conn_comp,
                                                                 int time_step) const {
    auto reach_nodes =
        conn_comp | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].data; });
    return cost_function->compute_cost({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

} // namespace reach_flow::driving_corridor
