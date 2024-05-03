#include "cr_reach_flow/executors/reach_set.hpp"

using namespace reach_flow::executors;

ReachSet::ReachSet(std::unique_ptr<reach_flow::layers::Layer<Node>> processing_layer)
    : layer(std::move(processing_layer)) {}

void ReachSet::compute(int time_step) {
    if (nodes_over_time.find(time_step - 1) == nodes_over_time.end()) {
        throw std::invalid_argument("Reachable sets for the previous time time_step (" + std::to_string(time_step - 1) +
                                    ") are not computed yet.");
    }

    const auto &previous_nodes = nodes_over_time.at(time_step - 1);

    // Deep copy of the previous sets
    auto new_nodes = std::vector<Node>{};
    new_nodes.reserve(previous_nodes.size());
    for (size_t i = 0; i < previous_nodes.size(); ++i) {
        // Copy node
        auto new_node = *previous_nodes[i];
        auto &parents = new_node.get_parent_ids();
        parents.clear();
        parents.emplace_back(i);
        new_nodes.push_back(new_node);
    }

    nodes_over_time[time_step].clear(); // Overwrite previously computed sets, if any
    for (auto &node : new_nodes) {
        auto processed = layer->process(time_step, node);
        // reserve space for the new nodes
        nodes_over_time[time_step].reserve(nodes_over_time[time_step].size() + processed.size());
        std::ranges::move(processed |
                              std::views::transform([](const auto &node) { return std::make_shared<Node>(node); }),
                          std::back_inserter(nodes_over_time[time_step]));
    }
}

void ReachSet::compute(int start, int end) {
    for (int i = start; i <= end; ++i) {
        compute(i);
    }
}
