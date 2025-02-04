#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/graphs/component_graph.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <boost/functional/hash.hpp>

namespace reach_flow::driving_corridor::cost_functions::connected_component {
template <nodes::BaseSetRepresented T> class PredictiveCost : public ConnectedComponentCost<T, double> {
  private:
    const int time_step_offset;
    const std::shared_ptr<graphs::ComponentGraph<T>> component_graph_prev_cycle;
    const std::shared_ptr<ConnectedComponentCost<T, double>> cost_function;
    const double cost_clamp;

    using IntersectionCacheKey = std::pair<std::shared_ptr<T>, typename graphs::ComponentGraph<T>::ReachGraphVertex>;
    std::unordered_map<IntersectionCacheKey, bool, boost::hash<IntersectionCacheKey>> intersection_cache;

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
     * Check whether two reach nodes intersect.
     *
     * @param reach_node First reach node.
     * @param reach_node_vertex Second reach node as vertex in the reachability graph underlying the component graph of
     *      the previous cycle.
     * @return True iff the reach nodes intersect.
     */
    bool reach_node_intersects(const std::shared_ptr<T> &reach_node,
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
     */
    PredictiveCost(std::shared_ptr<ConnectedComponentCost<T, double>> cost_function,
                   std::shared_ptr<graphs::ComponentGraph<T>> component_graph_prev_cycle,
                   const int time_step_offset = 1, const double cost_clamp = DEFAULT_CLAMP)
        : time_step_offset(time_step_offset), component_graph_prev_cycle(component_graph_prev_cycle),
          cost_function(std::move(cost_function)), cost_clamp(cost_clamp) {
        if (cost_clamp < 0.0) {
            throw std::invalid_argument("Cost clamp must be non-negative.");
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

template <nodes::BaseSetRepresented T> bool PredictiveCost<T>::conn_comp_intersects(
    const std::unordered_set<std::shared_ptr<T>> &conn_comp,
    const typename graphs::ComponentGraph<T>::ConnectedComponent &conn_comp_vertices) {
    const auto &reach_graph = component_graph_prev_cycle->get_reach_graph();
    for (const auto &reach_node_vertex : conn_comp_vertices) {
        for (const auto &reach_node : conn_comp) {
            if (reach_node_intersects(reach_node, reach_node_vertex)) {
                return true;
            }
        }
    }
    return false;
}

template <nodes::BaseSetRepresented T> bool PredictiveCost<T>::reach_node_intersects(
    const std::shared_ptr<T> &reach_node,
    const typename graphs::ComponentGraph<T>::ReachGraphVertex &reach_node_vertex) {
    auto key = std::make_pair(reach_node, reach_node_vertex);
    if (intersection_cache.contains(key)) {
        return intersection_cache.at(key);
    }

    const auto &reach_graph = component_graph_prev_cycle->get_reach_graph();
    // TODO: Require minimum intersection area?
    // const auto &node_set = reach_node->get_set();
    // const auto &vertex_set = reach_graph[reach_node_vertex].second->get_set();
    // auto result = node_set.lon_polygon().bounding_box().interior_intersects(vertex_set.lon_polygon().bounding_box())
    // &&
    //               node_set.lat_polygon().bounding_box().interior_intersects(vertex_set.lat_polygon().bounding_box());
    // We use the interior intersection here to avoid considering nodes that only touch on a boundary
    auto result = reach_node->get_set().interior_intersects(reach_graph[reach_node_vertex].second->get_set());

    intersection_cache.emplace(std::move(key), result);
    return result;
}

template <nodes::BaseSetRepresented T>
double PredictiveCost<T>::vertex_cost(const typename graphs::ComponentGraph<T>::Vertex &vertex) {
    if (cost_cache.contains(vertex)) {
        return cost_cache.at(vertex);
    }

    const auto &[time_step, conn_comp_vertices] = component_graph_prev_cycle->get_timed_node(vertex);
    const auto &reach_graph = component_graph_prev_cycle->get_reach_graph();
    auto conn_comp = conn_comp_vertices |
                     std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    auto cost = cost_function->compute_cost({conn_comp.begin(), conn_comp.end()}, time_step);

    cost_cache.emplace(vertex, cost);
    return cost;
}

template <nodes::BaseSetRepresented T>
double PredictiveCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    // Get vertices with matching time step of the previous cycle
    auto candidates = component_graph_prev_cycle->get_vertices_at_step(time_step + time_step_offset);

    // Select all candidates that intersect with the connected component as source vertices
    auto sources_ =
        candidates | std::views::filter([this, &conn_comp](const auto &candidate) {
            return conn_comp_intersects(conn_comp, component_graph_prev_cycle->get_timed_node(candidate).second);
        });
    std::unordered_set sources(sources_.begin(), sources_.end());

    // Compute the cost of the shortest path from any source to any goal and return it
    const auto final_step = component_graph_prev_cycle->get_final_time_step();
    const auto best_path_cost = component_graph_prev_cycle->shortest_path_cost(
        {sources.begin(), sources.end()},
        [this, &final_step](const auto &vertex) {
            return component_graph_prev_cycle->get_timed_node(vertex).first == final_step;
        },
        [this, &sources](const auto &vertex) { return sources.contains(vertex) ? 0.0 : vertex_cost(vertex); });
    return std::clamp(best_path_cost, 0.0, cost_clamp);
}
} // namespace reach_flow::driving_corridor::cost_functions::connected_component
