#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"

#include <boost/functional/hash.hpp>

#include <memory>
#include <set>
#include <unordered_set>

namespace reach_flow::driving_corridor {
template <nodes::BaseSetRepresented T, std::totally_ordered U> class FilteringDrivingCorridorExtractor
    : public DrivingCorridorExtractor<T, U> {
  private:
    std::unordered_set<std::set<std::shared_ptr<T>>, boost::hash<std::set<std::shared_ptr<T>>>> returned_corridors;

    /**
     * Remove driving corridors that have already been returned by a previous call to extract.
     *
     * @param driving_corridors The driving corridors to filter.
     * @return The filtered driving corridors.
     */
    std::vector<DrivingCorridor<T>> filter_corridors(std::vector<DrivingCorridor<T>> driving_corridors);

  public:
    using DrivingCorridorExtractor<T, U>::DrivingCorridorExtractor;

    /**
     * Extract driving corridors from the reachability graph.
     *
     * Corridors already returned by a previous call to this function are filtered out.
     *
     * @param comp_graph The reachability graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<DrivingCorridor<T>> extract(const graphs::ComponentGraph<T> &comp_graph,
                                            int max_corridors = std::numeric_limits<int>::max());
};

template <nodes::BaseSetRepresented T, std::totally_ordered U> std::vector<DrivingCorridor<T>>
FilteringDrivingCorridorExtractor<T, U>::extract(const graphs::ComponentGraph<T> &comp_graph, int max_corridors) {
    auto corridors = DrivingCorridorExtractor<T, U>::extract(comp_graph, max_corridors);
    return filter_corridors(std::move(corridors));
}

template <nodes::BaseSetRepresented T, std::totally_ordered U> std::vector<DrivingCorridor<T>>
FilteringDrivingCorridorExtractor<T, U>::filter_corridors(std::vector<DrivingCorridor<T>> driving_corridors) {
    std::vector<DrivingCorridor<T>> filtered_corridors;
    filtered_corridors.reserve(driving_corridors.size());
    for (auto &corridor : driving_corridors) {
        auto step_start = corridor.get_reach_graph().get_initial_time_step();
        auto step_end = corridor.get_reach_graph().get_final_time_step();

        // Get pointers to nodes contained in the corridor
        std::set<std::shared_ptr<T>> contained_nodes;
        for (int step = step_start; step <= step_end; ++step) {
            auto nodes_at_step = corridor.get_reach_graph().get_nodes_at_step(step);
            std::ranges::move(nodes_at_step, std::inserter(contained_nodes, contained_nodes.end()));
        }

        // If we haven't returned this corridor before, add it to the list of filtered corridors
        if (!returned_corridors.contains(contained_nodes)) {
            filtered_corridors.emplace_back(std::move(corridor));
            returned_corridors.emplace(std::move(contained_nodes));
        }
    }

    return filtered_corridors;
}

} // namespace reach_flow::driving_corridor
