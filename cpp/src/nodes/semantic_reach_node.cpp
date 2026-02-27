#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include "cr_reach_flow/layers/meta/grouped.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"

using namespace reach_flow::nodes;

namespace reach_flow::nodes {
std::shared_ptr<layers::Layer<SemanticReachNode>> SemanticReachNode::default_repartitioner = nullptr;
}

SemanticReachNode::SemanticReachNode(CollisionReachNode inner, model_checking::AutStateSet source_states,
                                     model_checking::AutStateSet target_states)
    : inner(std::move(inner)), source_states(std::move(source_states)), target_states(std::move(target_states)) {}

SemanticReachNode::SemanticReachNode(sets::BaseSet set, std::unordered_set<size_t> parent_ids,
                                     model_checking::AutStateSet source_states,
                                     model_checking::AutStateSet target_states)
    : inner(std::move(set), std::move(parent_ids)), source_states(std::move(source_states)),
      target_states(std::move(target_states)) {}

SemanticReachNode SemanticReachNode::copy_with_set(sets::BaseSet set_replacement) const {
    return SemanticReachNode{inner.copy_with_set(std::move(set_replacement)), source_states, target_states};
}

SemanticReachNode SemanticReachNode::copy_with_set_and_parents(sets::BaseSet set_replacement,
                                                               std::unordered_set<size_t> parent_replacement) const {
    return SemanticReachNode{inner.copy_with_set_and_parents(std::move(set_replacement), std::move(parent_replacement)),
                             source_states, target_states};
}

SemanticReachNode SemanticReachNode::transition_to(sets::BaseSet new_set,
                                                   model_checking::AutStateSet new_states) const {
    return SemanticReachNode{inner.copy_with_set(std::move(new_set)), target_states, std::move(new_states)};
}

std::shared_ptr<reach_flow::layers::Layer<SemanticReachNode>> SemanticReachNode::get_default_repartitioner() {
    if (default_repartitioner == nullptr) {
        auto position_repartitioner = std::make_shared<layers::repartition::PositionRepartitioner<SemanticReachNode>>();
        default_repartitioner =
            std::make_shared<layers::meta::Grouped<SemanticReachNode, automaton_annotation>>(position_repartitioner);
    }
    return default_repartitioner;
}
