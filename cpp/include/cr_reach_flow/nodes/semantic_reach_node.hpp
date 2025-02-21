#pragma once

#include "cr_reach_flow/driving_corridor/has_driving_corridor_group.hpp"
#include "cr_reach_flow/initializers/base_set/base_set_initializable.hpp"
#include "cr_reach_flow/layers/collision/collision_checkable.hpp"
#include "cr_reach_flow/layers/meta/annotated.hpp"
#include "cr_reach_flow/layers/propagation/propagatable.hpp"
#include "cr_reach_flow/layers/repartition/repartitionable.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splittable.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <boost/functional/hash.hpp>

#include <unordered_set>

namespace reach_flow::nodes {
class SemanticReachNode {
  private:
    CollisionReachNode inner;

    reach_flow::model_checking::StateSet source_states;
    reach_flow::model_checking::StateSet target_states;

    SemanticReachNode(CollisionReachNode inner, reach_flow::model_checking::StateSet source_states,
                      reach_flow::model_checking::StateSet target_states);

  public:
    explicit SemanticReachNode(reach_flow::sets::BaseSet set, std::unordered_set<size_t> parent_ids = {},
                               reach_flow::model_checking::StateSet source_states = {},
                               reach_flow::model_checking::StateSet target_states = {});

    [[nodiscard]] const CollisionReachNode &get_inner() const { return inner; }

    [[nodiscard]] const reach_flow::model_checking::StateSet &get_source_automaton_states() const {
        return source_states;
    }

    [[nodiscard]] SemanticReachNode copy_with_set(reach_flow::sets::BaseSet set_replacement) const;

    [[nodiscard]] SemanticReachNode copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                              std::unordered_set<size_t> parent_replacement) const;

    [[nodiscard]] reach_flow::sets::BaseSet &get_set() { return inner.get_set(); }

    [[nodiscard]] const reach_flow::sets::BaseSet &get_set() const { return inner.get_set(); }

    [[nodiscard]] std::unordered_set<size_t> &get_parent_ids() { return inner.get_parent_ids(); }

    void set_parent_ids(std::unordered_set<size_t> new_parent_ids) { inner.set_parent_ids(std::move(new_parent_ids)); }

    [[nodiscard]] const reach_flow::model_checking::StateSet &get_current_automaton_states() const {
        return target_states;
    }

    void set_current_automaton_states(reach_flow::model_checking::StateSet new_states) {
        target_states = std::move(new_states);
    }

    [[nodiscard]] SemanticReachNode transition_to(reach_flow::sets::BaseSet new_set,
                                                  reach_flow::model_checking::StateSet new_states) const;

    template <size_t annotation_idx>
        requires(annotation_idx == 0)
    [[nodiscard]] size_t get_annotation_hash() const {
        return boost::hash_value(std::tuple{source_states, target_states});
    }

    [[nodiscard]] size_t get_driving_corridor_group() const { return get_annotation_hash<0>(); }
};

static_assert(reach_flow::nodes::BaseSetRepresented<SemanticReachNode>, "SemanticReachNode must be BaseSetRepresented");
static_assert(reach_flow::initializers::base_set::BaseSetInitializable<SemanticReachNode>,
              "SemanticReachNode must be BaseSetInitializable");
static_assert(reach_flow::executors::TracksParents<SemanticReachNode>, "SemanticReachNode must be TracksParents");
static_assert(reach_flow::layers::propagation::Propagatable<SemanticReachNode>,
              "SemanticReachNode must be Propagatable");
static_assert(reach_flow::layers::collision::CollisionCheckable<SemanticReachNode>,
              "SemanticReachNode must be CollisionCheckable");
static_assert(reach_flow::layers::semantic::SemanticSplittable<SemanticReachNode>,
              "SemanticReachNode must be SemanticSplittable");
static_assert(reach_flow::layers::repartition::Repartitionable<SemanticReachNode>,
              "SemanticReachNode must be Repartitionable");
static_assert(reach_flow::layers::meta::Annotated<SemanticReachNode, 0>,
              "SemanticReachNode must be Annotated at index 0");
static_assert(reach_flow::driving_corridor::HasDrivingCorridorGroup<SemanticReachNode>,
              "SemanticReachNode must have a driving corridor group");

} // namespace reach_flow::nodes
