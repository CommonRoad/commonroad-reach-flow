#pragma once

#include "cr_reach_flow/layers/layer.hpp"

#include <memory>
#include <ranges>
#include <vector>

namespace reach_flow::layers::meta {
template <typename T> class Sequential : public reach_flow::layers::Layer<T> {
  private:
    std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> layers;

  public:
    explicit Sequential(std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> layers);

    std::vector<T> process(int time_step, T &node) override;

    std::vector<T> process_all(int time_step, std::vector<T> &nodes) override;
};

template <typename T> Sequential<T>::Sequential(std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> layers)
    : layers(std::move(layers)) {}

template <typename T> std::vector<T> Sequential<T>::process(int time_step, T &node) {
    auto new_nodes = std::vector<T>{node};

    for (auto &layer : layers) {
        auto processed = std::vector<T>{};
        for (auto &new_node : new_nodes) {
            std::ranges::move(layer->process(time_step, new_node), std::back_inserter(processed));
        }
        new_nodes = std::move(processed);
    }

    return new_nodes;
}

template <typename T> std::vector<T> Sequential<T>::process_all(int time_step, std::vector<T> &nodes) {
    for (auto &layer : layers) {
        nodes = layer->process_all(time_step, nodes);
    }

    return nodes;
}

} // namespace reach_flow::layers::meta
