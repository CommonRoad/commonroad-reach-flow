#pragma once

#include "cr_reach_flow/driving_corridor/has_driving_corridor_group.hpp"
#include "cr_reach_flow/layers/meta/annotated.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <iostream>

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
    std::unordered_map<size_t, std::vector<std::shared_ptr<T>>> reach_nodes_by_group;
    for (const auto &reach_node : reach_nodes) {
        reach_nodes_by_group[reach_node->get_driving_corridor_group()].push_back(reach_node);
    }
    std::vector<std::unordered_set<size_t>> connected_components;
    for (const auto &[group, nodes] : reach_nodes_by_group) {
        std::vector<std::unordered_set<size_t>> new_comps = ConnectedComponentExtractor<T>::connected_components(nodes);
        std::ranges::move(new_comps, std::back_inserter(connected_components));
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
