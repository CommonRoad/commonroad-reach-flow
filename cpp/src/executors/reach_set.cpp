#include "cr_reach_flow/executors/reach_set.hpp"

using namespace reach_flow::executors;

ReachSet::ReachSet(std::unique_ptr<reach_flow::initializers::NodeInitializer<Node>> initializer,
                   std::unique_ptr<reach_flow::layers::Layer<Node>> processing_layer)
    : initializer(std::move(initializer)), layer(std::move(processing_layer)) {}

void ReachSet::initialize(const State &state) {
    nodes_over_time.clear();

    auto time_step = static_cast<int>(state.getTimeStep());
    auto initial_nodes = initializer->initialize(state);
    nodes_over_time.reserve(initial_nodes.size());
    std::ranges::move(initial_nodes |
                          std::views::transform([](auto node) { return std::make_shared<Node>(std::move(node)); }),
                      std::back_inserter(nodes_over_time[time_step]));
    initialized_time_step = time_step;
}

void ReachSet::compute(int time_step) {
    if (!initialized_time_step.has_value()) {
        throw std::logic_error("Executor is not initialized. Call initialize() first.");
    }

    auto initialize = initialized_time_step.value() == time_step;
    std::vector<Node> new_nodes;
    if (initialize) {
        auto &nodes = nodes_over_time.at(time_step);
        new_nodes.reserve(nodes.size());
        std::transform(nodes.begin(), nodes.end(), std::back_inserter(new_nodes), [](auto node) { return *node; });
    } else {
        if (nodes_over_time.find(time_step - 1) == nodes_over_time.end()) {
            throw std::invalid_argument("Reachable sets for the previous time time_step (" +
                                        std::to_string(time_step - 1) + ") are not computed yet.");
        }

        const auto &previous_nodes = nodes_over_time.at(time_step - 1);

        // Deep copy of the previous sets
        new_nodes.reserve(previous_nodes.size());
        for (size_t i = 0; i < previous_nodes.size(); ++i) {
            // Copy node
            auto new_node = *previous_nodes[i];
            auto &parents = new_node.get_parent_ids();
            parents.clear();
            parents.emplace(i);
            new_nodes.emplace_back(std::move(new_node));
        }
    }

    auto processed = layer->process_all(time_step, new_nodes, initialize);
    nodes_over_time[time_step].clear(); // Overwrite previously computed sets, if any
    nodes_over_time[time_step].reserve(processed.size());
    std::ranges::move(processed |
                          std::views::transform([](auto node) { return std::make_shared<Node>(std::move(node)); }),
                      std::back_inserter(nodes_over_time[time_step]));
}

void ReachSet::compute(int start, int end) {
    for (auto i = start + 1; i <= end; ++i) {
        compute(i);
    }
}
