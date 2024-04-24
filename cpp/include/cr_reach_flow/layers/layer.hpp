#pragma once

#include <vector>

namespace reach_flow::layers {
template <typename T> class Layer {
  public:
    Layer() = default;
    virtual ~Layer() = default;

    virtual std::vector<T> process(int time_step, T &node) = 0;
};
} // namespace reach_flow::layers
