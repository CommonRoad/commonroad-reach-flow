#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

using namespace reach_flow::nodes;

SemanticReachNode::SemanticReachNode(reach_flow::nodes::CollisionReachNode inner,
                                     reach_flow::model_checking::StateSet source_states,
                                     reach_flow::model_checking::StateSet target_states)
    : inner(std::move(inner)), source_states(std::move(source_states)), target_states(std::move(target_states)) {}

SemanticReachNode::SemanticReachNode(reach_flow::sets::BaseSet set, std::unordered_set<size_t> parent_ids,
                                     reach_flow::model_checking::StateSet source_states,
                                     reach_flow::model_checking::StateSet target_states)
    : inner(std::move(set), std::move(parent_ids)), source_states(std::move(source_states)),
      target_states(std::move(target_states)) {}

SemanticReachNode SemanticReachNode::copy_with_set(reach_flow::sets::BaseSet set_replacement) const {
    return SemanticReachNode{inner.copy_with_set(std::move(set_replacement)), source_states, target_states};
}

SemanticReachNode SemanticReachNode::copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                               std::unordered_set<size_t> parent_replacement) const {
    return SemanticReachNode{inner.copy_with_set_and_parents(std::move(set_replacement), std::move(parent_replacement)),
                             source_states, target_states};
}
SemanticReachNode SemanticReachNode::transition_to(reach_flow::sets::BaseSet new_set,
                                                   reach_flow::model_checking::StateSet new_states) const {
    return SemanticReachNode{inner.copy_with_set(std::move(new_set)), target_states, std::move(new_states)};
}
