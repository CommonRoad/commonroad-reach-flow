#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

using namespace reach_flow::nodes;

DynamicReachNode::DynamicReachNode(std::optional<reach_flow::sets::BaseSet> set,
                                   std::optional<std::unordered_set<size_t>> parent_ids)
    : set(set), parent_ids(parent_ids) {}

DynamicReachNode::DynamicReachNode(reach_flow::sets::BaseSet set)
    : set(std::move(set)), parent_ids(std::unordered_set<size_t>{}) {}

DynamicReachNode DynamicReachNode::copy_with_set(reach_flow::sets::BaseSet set_replacement) const {
    return DynamicReachNode{std::move(set_replacement), parent_ids};
}

DynamicReachNode DynamicReachNode::copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                             std::unordered_set<size_t> parent_replacement) const {
    return DynamicReachNode{std::move(set_replacement), std::move(parent_replacement)};
}

reach_flow::sets::BaseSet &DynamicReachNode::get_set() {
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
