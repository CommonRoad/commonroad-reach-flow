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
};

template <typename T> Sequential<T>::Sequential(std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> layers)
    : layers(std::move(layers)) {}

template <typename T> std::vector<T> Sequential<T>::process(int time_step, T &node) {
    using namespace std::views;
    auto new_nodes = std::vector<T>{node};

    for (auto &layer : layers) {
        auto processed = std::vector<T>{};
        std::ranges::move(
            new_nodes | transform([&layer, time_step](auto &node) { return layer->process(time_step, node); }) | join,
            std::back_inserter(processed));
        new_nodes = std::move(processed);
    }

    return new_nodes;
}

} // namespace reach_flow::layers::meta
