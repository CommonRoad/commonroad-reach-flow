#pragma once

#include "cr_reach_flow/nodes/concepts/base_set_initializable.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/nodes/concepts/collision_checkable.hpp"
#include "cr_reach_flow/nodes/concepts/has_default_repartitioner.hpp"
#include "cr_reach_flow/nodes/concepts/propagatable.hpp"
#include "cr_reach_flow/nodes/concepts/repartitionable.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <unordered_set>

namespace reach_flow::nodes {
/**
 * A reach node that only supports collision checking layers.
 *
 * Please see the documentation of DynamicReachNode for information on the methods.
 */
class CollisionReachNode {
  private:
    sets::BaseSet set;

    std::unordered_set<size_t> parent_ids;

    static std::shared_ptr<layers::Layer<CollisionReachNode>> default_repartitioner;

  public:
    explicit CollisionReachNode(sets::BaseSet set, std::unordered_set<size_t> parent_ids = {});

    [[nodiscard]] CollisionReachNode copy_with_set(sets::BaseSet set_replacement) const;

    [[nodiscard]] CollisionReachNode copy_with_set_and_parents(sets::BaseSet set_replacement,
                                                               std::unordered_set<size_t> parent_replacement) const;

    [[nodiscard]] sets::BaseSet &get_set() { return set; }

    [[nodiscard]] const sets::BaseSet &get_set() const { return set; }

    [[nodiscard]] std::unordered_set<size_t> &get_parent_ids() { return parent_ids; }

    void set_parent_ids(std::unordered_set<size_t> new_parent_ids) { this->parent_ids = std::move(new_parent_ids); }

    static std::shared_ptr<layers::Layer<CollisionReachNode>> get_default_repartitioner();
};

static_assert(concepts::BaseSetRepresented<CollisionReachNode>, "CollisionReachNode must be BaseSetRepresented");
static_assert(concepts::BaseSetInitializable<CollisionReachNode>, "CollisionReachNode must be BaseSetInitializable");
static_assert(concepts::TracksParents<CollisionReachNode>, "CollisionReachNode must be TracksParents");
static_assert(concepts::Propagatable<CollisionReachNode>, "CollisionReachNode must be Propagatable");
static_assert(concepts::CollisionCheckable<CollisionReachNode>, "CollisionReachNode must be CollisionCheckable");
static_assert(concepts::Repartitionable<CollisionReachNode>, "CollisionReachNode must be Repartitionable");
static_assert(concepts::HasDefaultRepartitioner<CollisionReachNode>,
              "CollisionReachNode must have a default repartitioner");

} // namespace reach_flow::nodes
