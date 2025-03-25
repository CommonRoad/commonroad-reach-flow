#pragma once

#include "cr_reach_flow/layers/layer.hpp"

#include <chrono>
#include <memory>
#include <vector>

namespace reach_flow::layers::meta {
template <typename T> class Timed : public Layer<T> {
  private:
    std::shared_ptr<Layer<T>> inner_layer;

    std::chrono::microseconds execution_time = std::chrono::microseconds::zero();

  public:
    /**
     * Create a layer that measures the execution time of the given inner layer.
     *
     * @param inner_layer The inner layer used for processing.
     */
    explicit Timed(std::shared_ptr<Layer<T>> inner_layer);

    /**
     * Get the accumulated execution time in microseconds.
     *
     * @return The accumulated execution time in microseconds.
     */
    auto get_execution_time_us() const { return execution_time.count(); }

    /**
     * Get the accumulated execution time in seconds.
     *
     * @return The accumulated execution time in seconds.
     */
    auto get_execution_time_s() const {
        return std::chrono::duration_cast<std::chrono::duration<long double>>(execution_time).count();
    }

    /**
     * Reset the accumulated execution time.
     */
    void reset_execution_time() { execution_time = std::chrono::microseconds::zero(); }

    /**
     * Forward the processing of a single node to the inner layer and measure the time.
     *
     * @param time_step The current time step.
     * @param node The node to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    std::vector<T> process(int time_step, T &node, bool initialize = false) override;

    /**
     * Forward the processing of a vector of nodes to the inner layer and measure the time.
     *
     * @param time_step The current time step.
     * @param nodes The vector of nodes to process.
     * @param initialize This is true only for the first time step and allows layers to do additional initialization.
     * @return A vector of processed nodes.
     */
    std::vector<T> process_all(int time_step, std::vector<T> &nodes, bool initialize = false) override;
};

template <typename T> Timed<T>::Timed(std::shared_ptr<Layer<T>> inner_layer) : inner_layer(std::move(inner_layer)) {}

template <typename T> std::vector<T> Timed<T>::process(int time_step, T &node, bool initialize) {
    const auto tic = std::chrono::high_resolution_clock::now();
    auto result = inner_layer->process(time_step, node, initialize);
    const auto toc = std::chrono::high_resolution_clock::now();
    execution_time += std::chrono::duration_cast<std::chrono::microseconds>(toc - tic);
    return result;
}

template <typename T> std::vector<T> Timed<T>::process_all(int time_step, std::vector<T> &nodes, bool initialize) {
    const auto tic = std::chrono::high_resolution_clock::now();
    auto result = inner_layer->process_all(time_step, nodes, initialize);
    const auto toc = std::chrono::high_resolution_clock::now();
    execution_time += std::chrono::duration_cast<std::chrono::microseconds>(toc - tic);
    return result;
}

} // namespace reach_flow::layers::meta
