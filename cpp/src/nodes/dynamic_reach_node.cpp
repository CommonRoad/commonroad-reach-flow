#include <utility>

#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

using namespace reach_flow::nodes;

DynamicReachNode::DynamicReachNode(std::optional<reach_flow::sets::BaseSet> set,
                                   std::optional<std::unordered_set<size_t>> parent_ids,
                                   std::optional<reach_flow::model_checking::StateSet> source_states,
                                   std::optional<reach_flow::model_checking::StateSet> target_states)
    : set(std::move(set)), parent_ids(std::move(parent_ids)), source_states(std::move(source_states)),
      target_states(std::move(target_states)) {}

DynamicReachNode::DynamicReachNode(reach_flow::sets::BaseSet set) : set(std::move(set)) {}

DynamicReachNode DynamicReachNode::copy_with_set(reach_flow::sets::BaseSet set_replacement) const {
    return DynamicReachNode{std::move(set_replacement), parent_ids, source_states, target_states};
}

DynamicReachNode DynamicReachNode::copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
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

[[nodiscard]] const reach_flow::model_checking::StateSet &DynamicReachNode::get_current_automaton_states() const {
    if (!target_states.has_value()) {
        throw std::logic_error("Target automaton states are not present.");
    }
    return target_states.value();
}

void DynamicReachNode::set_current_automaton_states(reach_flow::model_checking::StateSet new_states) {
    target_states = std::move(new_states);
}

[[nodiscard]] DynamicReachNode DynamicReachNode::transition_to(reach_flow::sets::BaseSet new_set,
                                                               reach_flow::model_checking::StateSet new_states) const {
    return DynamicReachNode{std::move(new_set), parent_ids, target_states, std::move(new_states)};
}
