#pragma once

#include <vector>

namespace reach_flow::layers {
template <typename T> class Layer {
  public:
    Layer() = default;
    virtual ~Layer() = default;

    /**
     * Process a single node of the reachability graph at the given time step.
     *
     * @param time_step The current time step.
     * @param node The node to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    virtual std::vector<T> process(int time_step, T &node, bool initialize = false) = 0;

    /**
     * Process a vector of nodes at the given time step.
     *
     * @param time_step The current time step.
     * @param nodes The vector of nodes to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    virtual std::vector<T> process_all(int time_step, std::vector<T> &nodes, bool initialize = false) {
        std::vector<T> processed;
        for (auto &node : nodes) {
            auto processed_nodes = process(time_step, node, initialize);
            processed.reserve(processed.size() + processed_nodes.size());
            processed.insert(processed.end(), std::make_move_iterator(processed_nodes.begin()),
                             std::make_move_iterator(processed_nodes.end()));
        }
        return processed;
    }
};
} // namespace reach_flow::layers
