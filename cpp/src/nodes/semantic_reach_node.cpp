#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

using namespace reach_flow::nodes;

SemanticReachNode::SemanticReachNode(reach_flow::sets::BaseSet set, std::unordered_set<size_t> parent_ids)
    : set(std::move(set)), parent_ids(std::move(parent_ids)) {}

SemanticReachNode SemanticReachNode::copy_with_set(reach_flow::sets::BaseSet set_replacement) const {
    return SemanticReachNode{std::move(set_replacement), parent_ids};
}

SemanticReachNode SemanticReachNode::copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                               std::unordered_set<size_t> parent_replacement) const {
    return SemanticReachNode{std::move(set_replacement), std::move(parent_replacement)};
}
