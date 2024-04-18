#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

using namespace reach_flow::nodes;

SemanticReachNode::SemanticReachNode(reach_flow::sets::BaseSet set) : set(std::move(set)) {}
