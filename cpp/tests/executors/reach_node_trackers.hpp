#pragma once

#include "driving_corridor/cost_functions/reach_nodes.hpp"

#include "cr_reach_flow/executors/reach_node_tracker.hpp"

struct ReachNodeTrackers {
    inline static const ReachNodes reach_nodes;

    const reach_flow::executors::ReachNodeTracker<reach_flow::nodes::DynamicReachNode> tracker11{
        .node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node11),
        .parent_vertices = std::unordered_set<size_t>{11},
    };
    const reach_flow::executors::ReachNodeTracker<reach_flow::nodes::DynamicReachNode> tracker12{
        .node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node12),
        .parent_vertices = std::unordered_set<size_t>{12},
    };
    const reach_flow::executors::ReachNodeTracker<reach_flow::nodes::DynamicReachNode> tracker13{
        .node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node13),
        .parent_vertices = std::unordered_set<size_t>{13},
    };

    const reach_flow::executors::ReachNodeTracker<reach_flow::nodes::DynamicReachNode> tracker2{
        .node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node2),
        .parent_vertices = std::unordered_set<size_t>{2},
    };
    const reach_flow::executors::ReachNodeTracker<reach_flow::nodes::DynamicReachNode> tracker3{
        .node = std::make_shared<reach_flow::nodes::DynamicReachNode>(*reach_nodes.node3),
        .parent_vertices = std::unordered_set<size_t>{3},
    };
};
