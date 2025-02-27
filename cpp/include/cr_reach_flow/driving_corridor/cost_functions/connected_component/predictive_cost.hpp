#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/graphs/component_graph.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"

#include <boost/functional/hash.hpp>
#include <boost/geometry.hpp>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <nodes::concepts::BaseSetRepresented T> class PredictiveCost : public ConnectedComponentCost<T, double> {
  private:
    const int time_step_offset;
    const std::shared_ptr<graphs::ComponentGraph<T>> component_graph_prev_cycle;
    const std::shared_ptr<ConnectedComponentCost<T, double>> cost_function;
    const double cost_clamp;
    const double minimal_intersection_area;

    using IntersectionCacheKey = std::pair<std::shared_ptr<T>, typename graphs::ComponentGraph<T>::ReachGraphVertex>;
    std::unordered_map<IntersectionCacheKey, double, boost::hash<IntersectionCacheKey>> intersection_area_cache;

    std::unordered_map<typename graphs::ComponentGraph<T>::Vertex, double> cost_cache;

    /**
     * Check whether two connected components intersect.
     *
     * @param conn_comp First connected component as set of reach nodes.
     * @param conn_comp_vertices Second connected component as set of vertices in the reachability graph underlying the
     *      component graph of the previous cycle.
     * @return True iff the connected components intersect.
     */
    bool conn_comp_intersects(const std::unordered_set<std::shared_ptr<T>> &conn_comp,
                              const typename graphs::ComponentGraph<T>::ConnectedComponent &conn_comp_vertices);

    /**
     * Compute the size of the drivable area intersection of two reach nodes.
     *
     * @param reach_node First reach node.
     * @param reach_node_vertex Second reach node as vertex in the reachability graph underlying the component graph of
     *      the previous cycle.
     * @return The size of the intersection of the drivable areas.
     */
    double intersection_area(const std::shared_ptr<T> &reach_node,
                             const typename graphs::ComponentGraph<T>::ReachGraphVertex &reach_node_vertex);

    double intersection_area_impl(const std::shared_ptr<T> &reach_node,
                                  const typename graphs::ComponentGraph<T>::ReachGraphVertex &reach_node_vertex);

    /**
     * Determine the cost of a connected component represented by a vertex of the component graph of the previous cycle.
     *
     * @param vertex The vertex representing the connected component.
     * @return The cost of the connected component.
     */
    double vertex_cost(const typename graphs::ComponentGraph<T>::Vertex &vertex);

  public:
    static constexpr double DEFAULT_CLAMP = 10e6;
    static constexpr double DEFAULT_AREA = 0.01;

    /**
     * Construct a predictive cost using a given inner cost function.
     *
     * To estimate the future cost of a connected component, we match it to the component graph of the previous
     * planning cycle.
     *
     * @param cost_function The inner cost function to use.
     * @param component_graph_prev_cycle The component graph of the previous planning cycle.
     * @param time_step_offset The time step offset to the previous planning cycle.
     * @param cost_clamp The maximum cost value to return. Clamping can be useful to avoid invalidating all other costs,
     *      when the connected component cannot be matched to the previous planning cycle. Setting this to infinity
     *      will disable clamping.
     * @param minimal_intersection_area Determines when a connected component matches another connected component in the
     *      graph of the previous cycle. In addition to a regular intersection check, we require that the drivable area
     *      of the intersection constitutes at least this fraction of the total area of the connected component.
     */
    PredictiveCost(std::shared_ptr<ConnectedComponentCost<T, double>> cost_function,
                   std::shared_ptr<graphs::ComponentGraph<T>> component_graph_prev_cycle,
                   const int time_step_offset = 1, const double cost_clamp = DEFAULT_CLAMP,
                   const double minimal_intersection_area = DEFAULT_AREA)
        : time_step_offset(time_step_offset), component_graph_prev_cycle(component_graph_prev_cycle),
          cost_function(std::move(cost_function)), cost_clamp(cost_clamp),
          minimal_intersection_area(minimal_intersection_area) {
        if (cost_clamp < 0.0) {
            throw std::invalid_argument("Cost clamp must be non-negative.");
        }
        if (minimal_intersection_area < 0.0 || minimal_intersection_area > 1.0) {
            throw std::invalid_argument("Minimal intersection area must be in [0, 1].");
        }
    }

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * The cost is computed as the minimal future cost according to the estimated future evolution of the
     * connected component.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    double compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <nodes::concepts::BaseSetRepresented T> bool PredictiveCost<T>::conn_comp_intersects(
    const std::unordered_set<std::shared_ptr<T>> &conn_comp,
    const typename graphs::ComponentGraph<T>::ConnectedComponent &conn_comp_vertices) {
    const auto &reach_graph = component_graph_prev_cycle->get_reach_graph();
    double conn_comp_area =
        std::transform_reduce(conn_comp.begin(), conn_comp.end(), 0.0, std::plus{},
                              [](const auto &reach_node) { return reach_node->get_set().position_rectangle().area(); });
    double intersection = 0.0;
    for (const auto &reach_node : conn_comp) {
        for (const auto &reach_node_vertex : conn_comp_vertices) {
            intersection += intersection_area(reach_node, reach_node_vertex);
            if (intersection / conn_comp_area >= minimal_intersection_area) {
                return true;
            }
        }
    }
    return false;
}

template <nodes::concepts::BaseSetRepresented T> double
PredictiveCost<T>::intersection_area(const std::shared_ptr<T> &reach_node,
                                     const typename graphs::ComponentGraph<T>::ReachGraphVertex &reach_node_vertex) {
    auto key = std::make_pair(reach_node, reach_node_vertex);
    if (intersection_area_cache.contains(key)) {
        return intersection_area_cache.at(key);
    }

    auto result = intersection_area_impl(reach_node, reach_node_vertex);

    intersection_area_cache.emplace(std::move(key), result);
    return result;
}

template <nodes::concepts::BaseSetRepresented T> double PredictiveCost<T>::intersection_area_impl(
    const std::shared_ptr<T> &reach_node,
    const typename graphs::ComponentGraph<T>::ReachGraphVertex &reach_node_vertex) {
    const auto &reach_graph = component_graph_prev_cycle->get_reach_graph();
    const auto &node_set = reach_node->get_set();
    const auto &vertex_set = reach_graph[reach_node_vertex].data->get_set();

    // If the nodes do not intersect, the intersection area is zero
    if (!node_set.intersects(vertex_set)) {
        return 0.0;
    }

    // Compute the intersection of the drivable areas ...
    sets::Rectangle drivable_area_intersection;
    boost::geometry::intersection(node_set.position_rectangle(), vertex_set.position_rectangle(),
                                  drivable_area_intersection);
    if (boost::geometry::is_empty(drivable_area_intersection)) {
        return 0.0;
    }
    // ... and return its size
    return drivable_area_intersection.area();
}

template <nodes::concepts::BaseSetRepresented T>
double PredictiveCost<T>::vertex_cost(const typename graphs::ComponentGraph<T>::Vertex &vertex) {
    if (cost_cache.contains(vertex)) {
        return cost_cache.at(vertex);
    }

    const auto &timed_node = component_graph_prev_cycle->get_timed_node(vertex);
    const auto &reach_graph = component_graph_prev_cycle->get_reach_graph();
    auto conn_comp = timed_node.data |
                     std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].data; });
    auto cost = cost_function->compute_cost({conn_comp.begin(), conn_comp.end()}, timed_node.time_step);

    cost_cache.emplace(vertex, cost);
    return cost;
}

template <nodes::concepts::BaseSetRepresented T>
double PredictiveCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    // Get vertices with matching time step of the previous cycle
    auto candidates = component_graph_prev_cycle->get_vertices_at_step(time_step + time_step_offset);
    // Select all candidates that intersect with the connected component as source vertices
    std::unordered_set<typename graphs::ComponentGraph<T>::Vertex> sources;
    for (const auto &candidate : candidates) {
        if (conn_comp_intersects(conn_comp, component_graph_prev_cycle->get_timed_node(candidate).data)) {
            sources.emplace(candidate);
        }
    }

    if (sources.empty()) {
        // If we cannot find a match, we are conservative and underestimate the cost by returning 0
        return 0.0;
    }

    // Compute the cost of the shortest path from any source to any goal and return it
    const auto final_step = component_graph_prev_cycle->get_final_time_step();
    const auto best_path_cost = component_graph_prev_cycle->shortest_path_cost(
        {sources.begin(), sources.end()},
        [this, &final_step](const auto &vertex) {
            return component_graph_prev_cycle->get_timed_node(vertex).time_step == final_step;
        },
        [this, &sources](const auto &vertex) { return sources.contains(vertex) ? 0.0 : vertex_cost(vertex); });
    return std::clamp(best_path_cost, 0.0, cost_clamp);
}
} // namespace reach_flow::driving_corridor::cost_functions::connected_component
