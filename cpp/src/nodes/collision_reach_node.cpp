#include "cr_reach_flow/nodes/collision_reach_node.hpp"

#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"

using namespace reach_flow::nodes;

namespace reach_flow::nodes {
std::shared_ptr<layers::Layer<CollisionReachNode>> CollisionReachNode::default_repartitioner = nullptr;
}

CollisionReachNode::CollisionReachNode(sets::BaseSet set, std::unordered_set<size_t> parent_ids)
    : set(std::move(set)), parent_ids(std::move(parent_ids)) {}

CollisionReachNode CollisionReachNode::copy_with_set(sets::BaseSet set_replacement) const {
    return CollisionReachNode{std::move(set_replacement), parent_ids};
}

CollisionReachNode CollisionReachNode::copy_with_set_and_parents(sets::BaseSet set_replacement,
                                                                 std::unordered_set<size_t> parent_replacement) const {
    return CollisionReachNode{std::move(set_replacement), std::move(parent_replacement)};
}

std::shared_ptr<reach_flow::layers::Layer<CollisionReachNode>> CollisionReachNode::get_default_repartitioner() {
    if (default_repartitioner == nullptr) {
        default_repartitioner = std::make_shared<layers::repartition::PositionRepartitioner<CollisionReachNode>>();
    }
    return default_repartitioner;
}
