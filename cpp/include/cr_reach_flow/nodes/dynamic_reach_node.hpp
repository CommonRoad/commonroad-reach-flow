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
#include "cr_reach_flow/sets/base_set.hpp"

#include <optional>
#include <unordered_set>

namespace reach_flow::nodes {
/**
 * A reach node that supports all currently implemented layers.
 * It works by checking whether the required fields are present at runtime.
 */
class DynamicReachNode {
  private:
    std::optional<reach_flow::sets::BaseSet> set;
    std::optional<std::unordered_set<size_t>> parent_ids;
    std::optional<reach_flow::model_checking::StateSet> source_states;
    std::optional<reach_flow::model_checking::StateSet> target_states;

  public:
    static constexpr size_t automaton_annotation = 0;

    /**
     * Create a new reach node with the given optional set and parent ids.
     *
     * @param set The optional set of states represented by this node.
     * @param parent_ids The optional parent ids of this node.
     * @param source_states The optional source automaton states of this node.
     * @param target_states The optional target automaton states of this node.
     */
    explicit DynamicReachNode(std::optional<reach_flow::sets::BaseSet> set = std::nullopt,
                              std::optional<std::unordered_set<size_t>> parent_ids = std::nullopt,
                              std::optional<reach_flow::model_checking::StateSet> source_states = std::nullopt,
                              std::optional<reach_flow::model_checking::StateSet> target_states = std::nullopt);

    /**
     * Create a new reach node with the given set.
     *
     * @param set The set of states represented by this node.
     */
    explicit DynamicReachNode(reach_flow::sets::BaseSet set);

    /**
     * Create a copy of this node, replacing the set with the given set.
     *
     * @param set_replacement The new set to use.
     * @return The copied node with the new set.
     */
    [[nodiscard]] DynamicReachNode copy_with_set(reach_flow::sets::BaseSet set_replacement) const;

    /**
     * Create a copy of this node, replacing the set with the given set and the parent ids with the given parent ids.
     *
     * @param set_replacement The new set to use.
     * @param parent_replacement The new parent ids to use.
     * @return The copied node with the new set and parent ids.
     */
    [[nodiscard]] DynamicReachNode copy_with_set_and_parents(reach_flow::sets::BaseSet set_replacement,
                                                             std::unordered_set<size_t> parent_replacement) const;

    /**
     * Get a mutable reference to the set of this node.
     *
     * @return A mutable reference to the set of this node.
     * @throw std::logic_error If the set is not present.
     */
    [[nodiscard]] reach_flow::sets::BaseSet &get_set();

    /**
     * Get an immutable reference to the set of this node.
     *
     * @return An immutable reference to the set of this node.
     * @throw std::logic_error If the set is not present.
     */
    [[nodiscard]] const reach_flow::sets::BaseSet &get_set() const;

    /**
     * Get a mutable reference to the parent ids of this node.
     *
     * @return A mutable reference to the parent ids of this node.
     * @throw std::logic_error If the parent ids are not present.
     */
    [[nodiscard]] std::unordered_set<size_t> &get_parent_ids();

    /**
     * Set the parent ids of this node, populating the optional if it is not present.
     *
     * @param new_parent_ids The new set of parent ids.
     */
    void set_parent_ids(std::unordered_set<size_t> new_parent_ids);

    [[nodiscard]] const reach_flow::model_checking::StateSet &get_current_automaton_states() const;

    void set_current_automaton_states(reach_flow::model_checking::StateSet new_states);

    [[nodiscard]] DynamicReachNode transition_to(reach_flow::sets::BaseSet new_set,
                                                 reach_flow::model_checking::StateSet new_states) const;

    template <size_t annotation_idx>
        requires(annotation_idx == automaton_annotation)
    [[nodiscard]] size_t get_annotation_hash() const {
        if (!source_states.has_value() || !target_states.has_value()) {
            throw std::logic_error("Source and target states are not present.");
        }
        return boost::hash_value(std::tuple{source_states, target_states});
    }

    [[nodiscard]] size_t get_driving_corridor_group() const {
        if (!source_states.has_value() || !target_states.has_value()) {
            // If no annotation is present, all nodes belong to the same group
            return 0;
        } else {
            return boost::hash_value(std::tuple{source_states, target_states});
        }
    }
};

static_assert(reach_flow::nodes::BaseSetRepresented<DynamicReachNode>, "DynamicReachNode must be BaseSetRepresented");
static_assert(reach_flow::initializers::base_set::BaseSetInitializable<DynamicReachNode>,
              "DynamicReachNode must be BaseSetInitializable");
static_assert(reach_flow::executors::TracksParents<DynamicReachNode>, "DynamicReachNode must be TracksParents");
static_assert(reach_flow::layers::propagation::Propagatable<DynamicReachNode>, "DynamicReachNode must be Propagatable");
static_assert(reach_flow::layers::collision::CollisionCheckable<DynamicReachNode>,
              "DynamicReachNode must be CollisionCheckable");
static_assert(reach_flow::layers::semantic::SemanticSplittable<DynamicReachNode>,
              "DynamicReachNode must be SemanticSplittable");
static_assert(reach_flow::layers::repartition::Repartitionable<DynamicReachNode>,
              "DynamicReachNode must be Repartitionable");
static_assert(reach_flow::layers::meta::Annotated<DynamicReachNode, DynamicReachNode::automaton_annotation>,
              "DynamicReachNode must be Annotated with automaton states");
static_assert(reach_flow::driving_corridor::HasDrivingCorridorGroup<DynamicReachNode>,
              "DynamicReachNode must have a driving corridor group");

} // namespace reach_flow::nodes
