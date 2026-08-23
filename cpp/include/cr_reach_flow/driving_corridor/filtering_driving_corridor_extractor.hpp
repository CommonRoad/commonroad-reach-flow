#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"

#include <boost/functional/hash.hpp>

#include <memory>
#include <set>
#include <unordered_set>

namespace reach_flow::driving_corridor {
template <nodes::concepts::BaseSetRepresented T> class FilteringDrivingCorridorExtractor {
  private:
    using CostPtr = std::shared_ptr<cost_functions::connected_component::ConnectedComponentCost<T, double>>;

    DrivingCorridorExtractor<T> extractor;
    std::unordered_set<std::set<unsigned long>, boost::hash<std::set<unsigned long>>> returned_corridors;

    /**
     * Remove driving corridors that have already been returned by a previous call to extract/extract_with_costs.
     *
     * @param driving_corridors The driving corridors to filter.
     * @return The filtered driving corridors.
     */
    std::vector<std::pair<DrivingCorridor<T>, double>>
    filter_corridors(std::vector<std::pair<DrivingCorridor<T>, double>> driving_corridors);

  public:
    /**
     * Create a filtering driving corridor extractor using the given cost function.
     *
     * Compared to the regular driving corridor extractor, this extractor filters out corridors that have already been
     * returned by a previous call to extract/extract_with_costs
     *
     * CAVEAT: The filtering will only work properly if you always pass component graphs derived from the same
     * reachability graph to the extract/extract_with_costs functions. The reach graph may be modified by adding nodes
     * inbetween calls. If you compute a new reach graph from scratch, you should also reset the filtering extractor.
     * (Reason: Filtering is based on the IDs assigned to the nodes in the reach graph. These IDs are not unique across
     * multiple reach graph instances.)
     *
     * @param cost_function Optional cost function to determine the suitability of a connected component for motion
     *      planning. If this is std::nullopt, we use the negative exponential sum of the drivable area by default.
     */
    explicit FilteringDrivingCorridorExtractor(std::optional<CostPtr> cost_function = std::nullopt)
        : extractor(cost_function) {}

    /**
     * Extract driving corridors from the reachability graph.
     *
     * We prioritize corridors with the lowest cost according to the given cost function.
     * Corridors already returned by a previous call to this function or extract_with_costs are filtered out.
     *
     * @param component_graph The reachability graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<DrivingCorridor<T>> extract(const graphs::ComponentGraph<T> &component_graph,
                                            int max_corridors = std::numeric_limits<int>::max());

    /**
     * Extract driving corridors from the given component graph and determine their cost.
     *
     * We prioritize the corridors with the lowest cost according to the given cost function.
     * Corridors already returned by a previous call to this function or extract_with_costs are filtered out.
     *
     * @param component_graph The component graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors with costs.
     */
    std::vector<std::pair<DrivingCorridor<T>, double>>
    extract_with_costs(const graphs::ComponentGraph<T> &component_graph,
                       int max_corridors = std::numeric_limits<int>::max());
};

template <nodes::concepts::BaseSetRepresented T> std::vector<DrivingCorridor<T>>
FilteringDrivingCorridorExtractor<T>::extract(const graphs::ComponentGraph<T> &component_graph, int max_corridors) {
    auto corridors_with_costs = extract_with_costs(component_graph, max_corridors);

    // Remove cost values
    std::vector<DrivingCorridor<T>> without_costs;
    without_costs.reserve(corridors_with_costs.size());
    for (auto &[corridor, _] : corridors_with_costs) {
        without_costs.emplace_back(std::move(corridor));
    }
    return without_costs;
}

template <nodes::concepts::BaseSetRepresented T> std::vector<std::pair<DrivingCorridor<T>, double>>
FilteringDrivingCorridorExtractor<T>::extract_with_costs(const graphs::ComponentGraph<T> &component_graph,
                                                         int max_corridors) {
    auto corridors = extractor.extract_with_costs(component_graph, max_corridors);
    return filter_corridors(std::move(corridors));
}

template <nodes::concepts::BaseSetRepresented T>
std::vector<std::pair<DrivingCorridor<T>, double>> FilteringDrivingCorridorExtractor<T>::filter_corridors(
    std::vector<std::pair<DrivingCorridor<T>, double>> driving_corridors) {
    std::vector<std::pair<DrivingCorridor<T>, double>> filtered_corridors;
    filtered_corridors.reserve(driving_corridors.size());
    for (auto &[corridor, cost] : driving_corridors) {
        auto step_start = corridor.get_reach_graph().get_initial_time_step();
        auto step_end = corridor.get_reach_graph().get_final_time_step();

        // Get pointers to nodes contained in the corridor
        std::set<unsigned long> contained_node_ids;
        const auto &reach_graph = corridor.get_reach_graph();
        for (int step = step_start; step <= step_end; ++step) {
            for (const auto &vertex : reach_graph.get_vertices_at_step(step)) {
                contained_node_ids.emplace(reach_graph[vertex].id);
            }
        }

        // If we haven't returned this corridor before, add it to the list of filtered corridors
        if (!returned_corridors.contains(contained_node_ids)) {
            filtered_corridors.emplace_back(std::move(corridor), cost);
            returned_corridors.emplace(std::move(contained_node_ids));
        }
    }

    return filtered_corridors;
}

} // namespace reach_flow::driving_corridor
