#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <algorithm>
#include <ranges>
#include <unordered_map>
#include <utility>
#include <vector>

namespace reach_flow::executors {
class ReachSet {
  private:
    using Node = reach_flow::nodes::SemanticReachNode;
    using NodeVector = std::vector<std::shared_ptr<Node>>;

    std::unique_ptr<reach_flow::layers::Layer<Node>> layer;

    std::unordered_map<int, NodeVector> nodes_over_time;

  public:
    explicit ReachSet(std::unique_ptr<reach_flow::layers::Layer<Node>> processing_layer);

    inline void set_nodes(int time_step, NodeVector nodes) { nodes_over_time.emplace(time_step, std::move(nodes)); }

    inline const NodeVector &get_nodes(int time_step) const { return nodes_over_time.at(time_step); }

    void compute(int time_step, bool initialize = false);

    void compute(int start, int end);
};
} // namespace reach_flow::executors
