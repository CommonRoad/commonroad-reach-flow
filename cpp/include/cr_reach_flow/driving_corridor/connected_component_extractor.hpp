#pragma once

#include "cr_reach_flow/driving_corridor/has_driving_corridor_group.hpp"
#include "cr_reach_flow/layers/meta/annotated.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <iostream>
#include <ranges>

namespace reach_flow::driving_corridor {
template <reach_flow::nodes::BaseSetRepresented T> class ConnectedComponentExtractor {
  public:
    /**
     * Compute the connected components of the given reach nodes according to their drivable area.
     *
     * If two reach nodes have a different driving corridor group, they are always considered to be disconnected.
     *
     * @param reach_nodes The reach nodes to compute the connected components for.
     * @return A vector of connected components, where each component is a set of indices of the reach nodes.
     */
    static std::vector<std::unordered_set<size_t>>
    connected_components_by_annotation(const std::vector<std::shared_ptr<T>> &reach_nodes)
        requires(HasDrivingCorridorGroup<T>);

    /**
     * Compute the connected components of the given reach nodes according to their drivable area.
     *
     * All reach nodes are considered to be in the same driving corridor group, since they do not have an annotation.
     *
     * @param reach_nodes The reach nodes to compute the connected components for.
     * @return A vector of connected components, where each component is a set of indices of the reach nodes.
     */
    static std::vector<std::unordered_set<size_t>>
    connected_components_by_annotation(const std::vector<std::shared_ptr<T>> &reach_nodes)
        requires(!HasDrivingCorridorGroup<T>);

  private:
    /**
     * Compute the connected components of the given reach nodes according to their drivable area.
     *
     * @param reach_nodes The reach nodes to compute the connected components for.
     * @return A vector of connected components, where each component is a set of indices of the reach nodes.
     */
    static std::vector<std::unordered_set<size_t>>
    connected_components(const std::vector<std::shared_ptr<T>> &reach_nodes);
};

template <reach_flow::nodes::BaseSetRepresented T> std::vector<std::unordered_set<size_t>>
ConnectedComponentExtractor<T>::connected_components_by_annotation(const std::vector<std::shared_ptr<T>> &reach_nodes)
    requires(HasDrivingCorridorGroup<T>) {
    // Group reach nodes by their driving corridor group
    std::unordered_map<size_t, std::pair<std::vector<std::shared_ptr<T>>, std::vector<size_t>>> reach_nodes_by_group;
    for (size_t i = 0; i < reach_nodes.size(); ++i) {
        const auto &reach_node = reach_nodes[i];
        auto &pair = reach_nodes_by_group[reach_node->get_driving_corridor_group()];
        pair.first.emplace_back(reach_node);
        // Store the index into the original vector to map back later
        pair.second.emplace_back(i);
    }

    // Compute connected components for each group and map indices back to the original vector
    std::vector<std::unordered_set<size_t>> connected_components;
    for (const auto &[group, nodes] : reach_nodes_by_group) {
        std::vector<std::unordered_set<size_t>> new_comps =
            ConnectedComponentExtractor<T>::connected_components(nodes.first);
        std::ranges::move(new_comps | std::views::transform([&nodes](const auto &comp) {
                              // map indices into the group vector back to indices in the original vector
                              auto new_comp =
                                  comp | std::views::transform([&nodes](size_t idx) { return nodes.second[idx]; });
                              return std::unordered_set<size_t>{new_comp.begin(), new_comp.end()};
                          }),
                          std::back_inserter(connected_components));
    }
    return connected_components;
}

template <reach_flow::nodes::BaseSetRepresented T> std::vector<std::unordered_set<size_t>>
ConnectedComponentExtractor<T>::connected_components_by_annotation(const std::vector<std::shared_ptr<T>> &reach_nodes)
    requires(!HasDrivingCorridorGroup<T>) {
    return ConnectedComponentExtractor<T>::connected_components(reach_nodes);
}

template <reach_flow::nodes::BaseSetRepresented T> std::vector<std::unordered_set<size_t>>
ConnectedComponentExtractor<T>::connected_components(const std::vector<std::shared_ptr<T>> &reach_nodes) {
    auto rectangles =
        reach_nodes | std::views::transform([](const auto &node) { return node->get_set().position_rectangle(); });
    return reach_flow::sets::Rectangle::connected_components({rectangles.begin(), rectangles.end()});
}

} // namespace reach_flow::driving_corridor
