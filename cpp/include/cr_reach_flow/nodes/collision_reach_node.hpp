#pragma once

#include "cr_reach_flow/initializers/base_set/base_set_initializable.hpp"
#include "cr_reach_flow/layers/collision/collision_checkable.hpp"
#include "cr_reach_flow/layers/propagation/propagatable.hpp"
#include "cr_reach_flow/layers/repartition/repartitionable.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <unordered_set>

namespace reach_flow::nodes {
class CollisionReachNode {
  private:
    reach_flow::sets::BaseSet set;

    std::unordered_set<size_t> parent_ids;

  public:
    explicit CollisionReachNode(reach_flow::sets::BaseSet set, std::unordered_set<size_t> parent_ids = {});

    [[nodiscard]] CollisionReachNode copy_with_set(reach_flow::sets::BaseSet set_replacement) const;

    [[nodiscard]] CollisionReachNode copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                               std::unordered_set<size_t> parent_replacement) const;

    [[nodiscard]] reach_flow::sets::BaseSet &get_set() { return set; }

    [[nodiscard]] const reach_flow::sets::BaseSet &get_set() const { return set; }

    [[nodiscard]] std::unordered_set<size_t> &get_parent_ids() { return parent_ids; }

    void set_parent_ids(std::unordered_set<size_t> new_parent_ids) { this->parent_ids = std::move(new_parent_ids); }
};

static_assert(reach_flow::nodes::BaseSetRepresented<CollisionReachNode>,
              "CollisionReachNode must be BaseSetRepresented");
static_assert(reach_flow::initializers::base_set::BaseSetInitializable<CollisionReachNode>,
              "CollisionReachNode must be BaseSetInitializable");
static_assert(reach_flow::executors::TracksParents<CollisionReachNode>, "CollisionReachNode must be TracksParents");
static_assert(reach_flow::layers::propagation::Propagatable<CollisionReachNode>,
              "CollisionReachNode must be Propagatable");
static_assert(reach_flow::layers::collision::CollisionCheckable<CollisionReachNode>,
              "CollisionReachNode must be CollisionCheckable");
static_assert(reach_flow::layers::repartition::Repartitionable<CollisionReachNode>,
              "CollisionReachNode must be Repartitionable");

} // namespace reach_flow::nodes
