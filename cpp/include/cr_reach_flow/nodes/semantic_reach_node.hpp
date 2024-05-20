#pragma once

#include "cr_reach_flow/initializers/base_set/base_set_initializable.hpp"
#include "cr_reach_flow/layers/collision/collision_checkable.hpp"
#include "cr_reach_flow/layers/propagation/propagatable.hpp"
#include "cr_reach_flow/layers/repartition/repartitionable.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <unordered_set>

namespace reach_flow::nodes {
class SemanticReachNode {
  private:
    reach_flow::sets::BaseSet set;

    std::unordered_set<size_t> parent_ids;

  public:
    explicit SemanticReachNode(reach_flow::sets::BaseSet set, std::unordered_set<size_t> parent_ids = {});

    [[nodiscard]] SemanticReachNode copy_with_set(reach_flow::sets::BaseSet set_replacement) const;

    [[nodiscard]] SemanticReachNode copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                              std::unordered_set<size_t> parent_replacement) const;

    [[nodiscard]] reach_flow::sets::BaseSet &get_set() { return set; }

    [[nodiscard]] std::unordered_set<size_t> &get_parent_ids() { return parent_ids; }

    void set_parent_ids(std::unordered_set<size_t> new_parent_ids) { this->parent_ids = std::move(new_parent_ids); }
};

static_assert(reach_flow::initializers::base_set::BaseSetInitializable<SemanticReachNode>,
              "SemanticReachNode must be BaseSetInitializable");
static_assert(reach_flow::executors::TracksParents<SemanticReachNode>, "SemanticReachNode must be TracksParents");
static_assert(reach_flow::layers::propagation::Propagatable<SemanticReachNode>,
              "SemanticReachNode must be Propagatable");
static_assert(reach_flow::layers::collision::CollisionCheckable<SemanticReachNode>,
              "SemanticReachNode must be CollisionCheckable");
static_assert(reach_flow::layers::repartition::Repartitionable<SemanticReachNode>,
              "SemanticReachNode must be Repartitionable");

} // namespace reach_flow::nodes
