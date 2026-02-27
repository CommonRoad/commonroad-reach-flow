#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/concepts/annotated.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_initializable.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/nodes/concepts/collision_checkable.hpp"
#include "cr_reach_flow/nodes/concepts/has_default_repartitioner.hpp"
#include "cr_reach_flow/nodes/concepts/has_driving_corridor_group.hpp"
#include "cr_reach_flow/nodes/concepts/propagatable.hpp"
#include "cr_reach_flow/nodes/concepts/repartitionable.hpp"
#include "cr_reach_flow/nodes/concepts/semantic_splittable.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <boost/functional/hash.hpp>

#include <unordered_set>

namespace reach_flow::nodes {
/**
 * A reach node that only supports collision checking and semantic splitting layers.
 *
 * Please see the documentation of DynamicReachNode for information on the methods.
 */
class SemanticReachNode {
  private:
    CollisionReachNode inner;

    model_checking::AutStateSet source_states;
    model_checking::AutStateSet target_states;

    SemanticReachNode(CollisionReachNode inner, model_checking::AutStateSet source_states,
                      model_checking::AutStateSet target_states);

    static std::shared_ptr<layers::Layer<SemanticReachNode>> default_repartitioner;

  public:
    static constexpr size_t automaton_annotation = 0;

    explicit SemanticReachNode(sets::BaseSet set, std::unordered_set<size_t> parent_ids = {},
                               model_checking::AutStateSet source_states = {},
                               model_checking::AutStateSet target_states = {});

    [[nodiscard]] const CollisionReachNode &get_inner() const { return inner; }

    [[nodiscard]] const model_checking::AutStateSet &get_source_automaton_states() const { return source_states; }

    [[nodiscard]] SemanticReachNode copy_with_set(sets::BaseSet set_replacement) const;

    [[nodiscard]] SemanticReachNode copy_with_set_and_parents(sets::BaseSet set_replacement,
                                                              std::unordered_set<size_t> parent_replacement) const;

    [[nodiscard]] sets::BaseSet &get_set() { return inner.get_set(); }

    [[nodiscard]] const sets::BaseSet &get_set() const { return inner.get_set(); }

    [[nodiscard]] std::unordered_set<size_t> &get_parent_ids() { return inner.get_parent_ids(); }

    void set_parent_ids(std::unordered_set<size_t> new_parent_ids) { inner.set_parent_ids(std::move(new_parent_ids)); }

    [[nodiscard]] const model_checking::AutStateSet &get_current_automaton_states() const { return target_states; }

    void set_current_automaton_states(model_checking::AutStateSet new_states) { target_states = std::move(new_states); }

    [[nodiscard]] SemanticReachNode transition_to(sets::BaseSet new_set, model_checking::AutStateSet new_states) const;

    template <size_t annotation_idx>
        requires(annotation_idx == automaton_annotation)
    [[nodiscard]] size_t get_annotation_hash() const {
        return boost::hash_value(std::tuple{source_states, target_states});
    }

    [[nodiscard]] size_t get_driving_corridor_group() const { return get_annotation_hash<automaton_annotation>(); }

    static std::shared_ptr<layers::Layer<SemanticReachNode>> get_default_repartitioner();
};

static_assert(concepts::BaseSetRepresented<SemanticReachNode>, "SemanticReachNode must be BaseSetRepresented");
static_assert(concepts::BaseSetInitializable<SemanticReachNode>, "SemanticReachNode must be BaseSetInitializable");
static_assert(concepts::TracksParents<SemanticReachNode>, "SemanticReachNode must be TracksParents");
static_assert(concepts::Propagatable<SemanticReachNode>, "SemanticReachNode must be Propagatable");
static_assert(concepts::CollisionCheckable<SemanticReachNode>, "SemanticReachNode must be CollisionCheckable");
static_assert(concepts::SemanticSplittable<SemanticReachNode>, "SemanticReachNode must be SemanticSplittable");
static_assert(concepts::Repartitionable<SemanticReachNode>, "SemanticReachNode must be Repartitionable");
static_assert(concepts::Annotated<SemanticReachNode, SemanticReachNode::automaton_annotation>,
              "SemanticReachNode must be Annotated with automaton states");
static_assert(concepts::HasDrivingCorridorGroup<SemanticReachNode>,
              "SemanticReachNode must have a driving corridor group");
static_assert(concepts::HasDefaultRepartitioner<SemanticReachNode>,
              "SemanticReachNode must have a default repartitioner");

} // namespace reach_flow::nodes
