#pragma once

#include "cr_reach_flow/layers/layer.hpp"

#include <memory>
#include <vector>

namespace reach_flow::layers::meta {
template <typename T> class Sequential : public reach_flow::layers::Layer<T> {
  private:
    std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> layers;

  public:
    explicit Sequential(std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> &layers);

    std::vector<T> process(T &set) override;
};

template <typename T> Sequential<T>::Sequential(std::vector<std::unique_ptr<reach_flow::layers::Layer<T>>> &layers)
    : layers(std::move(layers)) {}

template <typename T> std::vector<T> Sequential<T>::process(T &set) {
    using namespace std::ranges::views;
    auto new_sets = std::vector<T>{set};

    for (auto &layer : layers) {
        auto processed = std::vector<reach_flow::sets::BaseSet>{};
        std::ranges::move(new_sets | transform([&layer](auto &set) { return layer->process(set); }) | join,
                          std::back_inserter(processed));
        new_sets = std::move(processed);
    }

    return new_sets;
}

} // namespace reach_flow::layers::meta
