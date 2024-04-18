#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

using namespace reach_flow::nodes;

SemanticReachNode::SemanticReachNode(reach_flow::sets::BaseSet set, std::vector<size_t> parent_ids)
    : set(std::move(set)), parent_ids(std::move(parent_ids)) {}
