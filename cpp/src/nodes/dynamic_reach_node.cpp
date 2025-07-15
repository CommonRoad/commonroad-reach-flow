#include <utility>

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include "cr_reach_flow/layers/meta/grouped.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"

using namespace reach_flow::nodes;

namespace reach_flow::nodes {
std::shared_ptr<layers::Layer<DynamicReachNode>> DynamicReachNode::default_repartitioner = nullptr;
}

DynamicReachNode::DynamicReachNode(std::optional<sets::BaseSet> set,
                                   std::optional<std::unordered_set<size_t>> parent_ids,
                                   std::optional<model_checking::AutStateSet> source_states,
                                   std::optional<model_checking::AutStateSet> target_states)
    : set(std::move(set)), parent_ids(std::move(parent_ids)), source_states(std::move(source_states)),
      target_states(std::move(target_states)) {}

DynamicReachNode::DynamicReachNode(sets::BaseSet set) : set(std::move(set)) {}

DynamicReachNode DynamicReachNode::copy_with_set(sets::BaseSet set_replacement) const {
    return DynamicReachNode{std::move(set_replacement), parent_ids, source_states, target_states};
}

DynamicReachNode DynamicReachNode::copy_with_set_and_parents(sets::BaseSet set_replacement,
                                                             std::unordered_set<size_t> parent_replacement) const {
    return DynamicReachNode{std::move(set_replacement), std::move(parent_replacement), source_states, target_states};
}

reach_flow::sets::BaseSet &DynamicReachNode::get_set() {
    if (!set.has_value()) {
        throw std::logic_error("Set is not present.");
    }
    return set.value();
}

const reach_flow::sets::BaseSet &DynamicReachNode::get_set() const {
    if (!set.has_value()) {
        throw std::logic_error("Set is not present.");
    }
    return set.value();
}

std::unordered_set<size_t> &DynamicReachNode::get_parent_ids() {
    if (!parent_ids.has_value()) {
        throw std::logic_error("Parent ids are not present.");
    }
    return parent_ids.value();
}

void DynamicReachNode::set_parent_ids(std::unordered_set<size_t> new_parent_ids) {
    parent_ids = std::move(new_parent_ids);
}

[[nodiscard]] const reach_flow::model_checking::AutStateSet &DynamicReachNode::get_current_automaton_states() const {
    if (!target_states.has_value()) {
        throw std::logic_error("Current automaton states are not present.");
    }
    return target_states.value();
}

void DynamicReachNode::set_current_automaton_states(model_checking::AutStateSet new_states) {
    target_states = std::move(new_states);
}

[[nodiscard]] DynamicReachNode DynamicReachNode::transition_to(sets::BaseSet new_set,
                                                               model_checking::AutStateSet new_states) const {
    return DynamicReachNode{std::move(new_set), parent_ids, target_states, std::move(new_states)};
}

std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>> DynamicReachNode::get_default_repartitioner() {
    if (default_repartitioner == nullptr) {
        auto position_repartitioner = std::make_shared<layers::repartition::PositionRepartitioner<DynamicReachNode>>();
        default_repartitioner =
            std::make_shared<layers::meta::Grouped<DynamicReachNode, automaton_annotation>>(position_repartitioner);
    }
    return default_repartitioner;
}
