#pragma once

#include <commonroad_cpp/obstacle/state.h>

#include <vector>

namespace reach_flow::initializers {
template <typename T> class NodeInitializer {
  public:
    NodeInitializer() = default;
    virtual ~NodeInitializer() = default;

    /**
     * Create reach nodes from the given initial state.
     *
     * @param initial_state Initial state of the ego vehicle.
     * @return A vector of reach nodes representing the initial state.
     */
    virtual std::vector<T> initialize(const State &initial_state) = 0;
};
} // namespace reach_flow::initializers
