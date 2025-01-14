#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/meta/annotated.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::layers::meta {
template <typename T, size_t annotation_idx>
    requires Annotated<T, annotation_idx>
class Grouped : public reach_flow::layers::Layer<T> {
  private:
    std::shared_ptr<reach_flow::layers::Layer<T>> inner_layer;

  public:
    /**
     * Create a layer that groups nodes by their annotation at annotation_idx and processes them with the given inner
     * layer.
     *
     * @param inner_layer The inner layer used for processing.
     */
    explicit Grouped(std::shared_ptr<reach_flow::layers::Layer<T>> inner_layer);

    /**
     * Forward the processing of a single node to the inner layer.
     *
     * @param time_step The current time step.
     * @param node The node to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    std::vector<T> process(int time_step, T &node, bool initialize = false) override;

    /**
     * Group the nodes by their annotation at annotation_idx and then forward the processing to the inner layer.
     *
     * @param time_step The current time step.
     * @param nodes The vector of nodes to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    std::vector<T> process_all(int time_step, std::vector<T> &nodes, bool initialize = false) override;
};

template <typename T, size_t annotation_idx>
    requires Annotated<T, annotation_idx>
Grouped<T, annotation_idx>::Grouped(std::shared_ptr<reach_flow::layers::Layer<T>> inner_layer)
    : inner_layer(std::move(inner_layer)) {}

template <typename T, size_t annotation_idx>
    requires Annotated<T, annotation_idx>
std::vector<T> Grouped<T, annotation_idx>::process(int time_step, T &node, bool initialize) {
    return inner_layer->process(time_step, node, initialize);
}

template <typename T, size_t annotation_idx>
    requires Annotated<T, annotation_idx>
std::vector<T> Grouped<T, annotation_idx>::process_all(int time_step, std::vector<T> &nodes, bool initialize) {
    // Group all nodes by their annotations
    std::unordered_map<size_t, std::vector<T>> groups{};
    groups.reserve(nodes.size());
    for (const auto &node : nodes) {
        auto hash = node.template get_annotation_hash<annotation_idx>();
        groups[hash].emplace_back(std::move(node));
    }

    // Process each group separately
    std::vector<T> processed{};
    for (auto &[_, group] : groups) {
        std::ranges::move(inner_layer->process_all(time_step, group, initialize), std::back_inserter(processed));
    }

    return processed;
}

} // namespace reach_flow::layers::meta
