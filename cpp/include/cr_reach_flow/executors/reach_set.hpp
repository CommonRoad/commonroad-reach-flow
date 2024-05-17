#pragma once

#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/obstacle/state.h>

#include <algorithm>
#include <optional>
#include <ranges>
#include <unordered_map>
#include <utility>
#include <vector>

namespace reach_flow::executors {
class ReachSet {
  private:
    using Node = reach_flow::nodes::SemanticReachNode;
    using NodeVector = std::vector<std::shared_ptr<Node>>;

    std::unique_ptr<reach_flow::initializers::NodeInitializer<Node>> initializer;
    std::optional<int> initialized_time_step{std::nullopt};

    std::unique_ptr<reach_flow::layers::Layer<Node>> layer;

    std::unordered_map<int, NodeVector> nodes_over_time;

  public:
    ReachSet(std::unique_ptr<reach_flow::initializers::NodeInitializer<Node>> initializer,
             std::unique_ptr<reach_flow::layers::Layer<Node>> processing_layer);

    const NodeVector &get_nodes(int time_step) const { return nodes_over_time.at(time_step); }

    void initialize(const State &state);

    void compute(int time_step);

    void compute(int start, int end);
};
} // namespace reach_flow::executors
