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
template <typename T, std::totally_ordered U> class DrivingCorridorExtractor {
  private:
    using CompVertex = typename graphs::ComponentGraph<T>::Vertex;
    using CompVertexSet = std::unordered_set<CompVertex>;
    using ConnectedComponent = typename graphs::ComponentGraph<T>::ConnectedComponent;
    using CostPtr = std::shared_ptr<cost_functions::connected_component::ConnectedComponentCost<T, U>>;
    using CostFactory = cost_functions::CostFactory<T>;

    const CostPtr cost_function;

    /**
     * Extract driving corridors up to a certain time step.
     *
     * @param comp_graph The component graph.
     * @param time_step The time step up to which to extract the driving corridors.
     * @param current_vertices The component graph vertices to consider at the current time step.
     * @param max_corridors The maximum number of corridors to extract.
     * @return A vector of sets of vertices, each representing a driving corridor.
     */
    std::vector<CompVertexSet> extract_up_to_time(const graphs::ComponentGraph<T> &comp_graph, int time_step,
                                                  const std::vector<CompVertex> &current_vertices,
                                                  int max_corridors) const;

    /**
     * Get the cost of a set of vertices (connected component) at the current time step.
     *
     * @param reach_graph The reachability graph.
     * @param conn_comp A connected component represented by a set of vertices of the reachability graph.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    U get_connected_component_cost(const graphs::ReachGraph<T> &reach_graph, const ConnectedComponent &conn_comp,
                                   int time_step) const;

    /**
     * Create the default drivability cost (negative exponential sum of drivable area).
     *
     * @return The default drivability cost.
     */
    static CostPtr make_default_drivability_cost()
        requires(std::same_as<U, double>)
    {
        return CostFactory::make_neg_exp_sum_cost(CostFactory::make_area_cost());
    }

    /**
     * Filter the component graph to only contain the given vertices and return the underlying reachability graph.
     *
     * @param comp_graph The component graph.
     * @param vertices The vertices to keep.
     * @return The reachability graph containing only those vertices contained in the filtered component graph.
     */
    static graphs::ReachGraph<T> reach_graph_from_comp_vertices(const graphs::ComponentGraph<T> &comp_graph,
                                                                const CompVertexSet &vertices) {
        std::unordered_set<typename graphs::ReachGraph<T>::Vertex> reach_vertices;
        for (const auto &vertex : vertices) {
            reach_vertices.insert(comp_graph[vertex].second.begin(), comp_graph[vertex].second.end());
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
        requires(std::same_as<U, double>)
        : cost_function(std::move(cost_function.value_or(make_default_drivability_cost()))) {}

    /**
     * Create a driving corridor extractor using the given cost function.
     *
     * @param cost_function cost function to determine the suitability of a connected component for motion planning.
     */
    explicit DrivingCorridorExtractor(CostPtr cost_function)
        requires(!std::same_as<U, double>)
        : cost_function(std::move(cost_function)) {}

    /**
     * Extract driving corridors from the given component graph.
     *
     * @param component_graph The component graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<DrivingCorridor<T>> extract(const graphs::ComponentGraph<T> &component_graph,
                                            int max_corridors = std::numeric_limits<int>::max());
};

template <typename T, std::totally_ordered U> std::vector<DrivingCorridor<T>>
DrivingCorridorExtractor<T, U>::extract(const graphs::ComponentGraph<T> &component_graph, int max_corridors) {
    if (component_graph.get_initial_time_step() > component_graph.get_final_time_step()) {
        // No corridors if graph is empty
        return {};
    }
    // Find nodes at the final time step overlapping with the goal shape
    auto terminal_step = component_graph.get_final_time_step();
    auto terminal_vertices = component_graph.get_vertices_at_step(terminal_step);

    // Compute sets of vertices, each representing a driving corridor
    auto all_dc_vertices = extract_up_to_time(component_graph, terminal_step, terminal_vertices, max_corridors);

    // Convert to actual driving corridors by extracting the corresponding subgraph from the reachability graph
    auto driving_corridors = all_dc_vertices | std::views::transform([&component_graph](const auto &vertices) {
                                 return DrivingCorridor<T>{reach_graph_from_comp_vertices(component_graph, vertices)};
                             }) |
                             std::views::take(max_corridors);
    return {driving_corridors.begin(), driving_corridors.end()};
}

template <typename T, std::totally_ordered U> std::vector<typename DrivingCorridorExtractor<T, U>::CompVertexSet>
DrivingCorridorExtractor<T, U>::extract_up_to_time(const graphs::ComponentGraph<T> &comp_graph, int time_step,
                                                   const std::vector<CompVertex> &current_vertices,
                                                   int max_corridors) const {
    if (time_step < comp_graph.get_initial_time_step()) {
        // If we surpassed the initial step, return an empty set of vertices, which initiates a new corridor
        return {{}};
    }

    // Compute the cost of each connected component and sort by cost ascending
    auto conn_comps_cost_ =
        current_vertices | std::views::transform([this, &comp_graph, &time_step](const auto &vertex) {
            auto cost =
                get_connected_component_cost(comp_graph.get_reach_graph(), comp_graph[vertex].second, time_step);
            return std::make_pair(vertex, std::move(cost));
        });
    std::vector<std::pair<CompVertex, U>> conn_comps_cost{conn_comps_cost_.begin(), conn_comps_cost_.end()};
    // We need to return a reference from the lambda to avoid copying LazyLexValues when comparing
    std::ranges::sort(conn_comps_cost, std::less{}, [](auto &pair) -> U & { return pair.second; });

    std::vector<CompVertexSet> all_dc_vertices;
    for (const auto &conn_comp : conn_comps_cost | std::views::keys) {
        if (all_dc_vertices.size() >= max_corridors) {
            // Stop if we already have enough corridors
            break;
        }

        // Recursively compute the driving corridors for the predecessors
        const auto &predecessors = comp_graph.get_predecessors(conn_comp);
        auto all_dc_vertices_rec =
            extract_up_to_time(comp_graph, time_step - 1, predecessors, max_corridors - all_dc_vertices.size());

        // Add the vertices of the current connected component to all driving corridors
        for (auto &dc_vertices : all_dc_vertices_rec) {
            dc_vertices.insert(conn_comp);
        }

        std::ranges::move(all_dc_vertices_rec, std::back_inserter(all_dc_vertices));
    }

    return all_dc_vertices;
}

template <typename T, std::totally_ordered U>
U DrivingCorridorExtractor<T, U>::get_connected_component_cost(const graphs::ReachGraph<T> &reach_graph,
                                                               const ConnectedComponent &conn_comp,
                                                               int time_step) const {
    auto reach_nodes =
        conn_comp | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    return cost_function->compute_cost({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

} // namespace reach_flow::driving_corridor
