#pragma once

#include "driving_corridor/connected_base_sets.hpp"

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <memory>

struct ReachNodes {
    inline static const ConnectedBaseSets base_sets;

    const std::shared_ptr<reach_flow::nodes::DynamicReachNode> node11 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{11});
    const std::shared_ptr<reach_flow::nodes::DynamicReachNode> node12 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{12});
    const std::shared_ptr<reach_flow::nodes::DynamicReachNode> node13 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{13});

    const std::shared_ptr<reach_flow::nodes::DynamicReachNode> node2 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{2});
    const std::shared_ptr<reach_flow::nodes::DynamicReachNode> node3 =
        std::make_shared<reach_flow::nodes::DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{3});
};
