#pragma once

#include "cr_reach_flow/layers/layer.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::layers::meta {
template <typename T> class Sequential : public reach_flow::layers::Layer<T> {
  private:
    std::vector<std::shared_ptr<reach_flow::layers::Layer<T>>> layers;

  public:
    /**
     * Create a layer that processes nodes sequentially through all given layers.
     *
     * @param layers The inner layers used for processing.
     */
    explicit Sequential(std::vector<std::shared_ptr<reach_flow::layers::Layer<T>>> layers);

    /**
     * Forward the processing of a single node sequentially through all layers.
     *
     * @param time_step The current time step.
     * @param node The node to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    std::vector<T> process(int time_step, T &node, bool initialize = false) override;

    /**
     * Forward the processing of a vector of nodes sequentially through all layers.
     *
     * @param time_step The current time step.
     * @param nodes The vector of nodes to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    std::vector<T> process_all(int time_step, std::vector<T> &nodes, bool initialize = false) override;
};

template <typename T> Sequential<T>::Sequential(std::vector<std::shared_ptr<reach_flow::layers::Layer<T>>> layers)
    : layers(std::move(layers)) {}

template <typename T> std::vector<T> Sequential<T>::process(int time_step, T &node, bool initialize) {
    auto new_nodes = std::vector<T>{node};

    for (auto &layer : layers) {
        auto processed = std::vector<T>{};
        for (auto &new_node : new_nodes) {
            std::ranges::move(layer->process(time_step, new_node, initialize), std::back_inserter(processed));
        }
        new_nodes = std::move(processed);
    }

    return new_nodes;
}

template <typename T> std::vector<T> Sequential<T>::process_all(int time_step, std::vector<T> &nodes, bool initialize) {
    for (auto &layer : layers) {
        if (nodes.empty()) {
            break;
        }
        nodes = layer->process_all(time_step, nodes, initialize);
    }

    return nodes;
}

} // namespace reach_flow::layers::meta
