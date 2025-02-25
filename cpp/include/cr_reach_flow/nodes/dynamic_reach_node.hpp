#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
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

#include <optional>
#include <unordered_set>

namespace reach_flow::nodes {
/**
 * A reach node that supports all currently implemented layers.
 * It works by checking whether the required fields are present at runtime.
 */
class DynamicReachNode {
  private:
    std::optional<sets::BaseSet> set;
    std::optional<std::unordered_set<size_t>> parent_ids;
    std::optional<model_checking::StateSet> source_states;
    std::optional<model_checking::StateSet> target_states;

    static std::shared_ptr<layers::Layer<DynamicReachNode>> default_repartitioner;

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
    explicit DynamicReachNode(std::optional<sets::BaseSet> set = std::nullopt,
                              std::optional<std::unordered_set<size_t>> parent_ids = std::nullopt,
                              std::optional<model_checking::StateSet> source_states = std::nullopt,
                              std::optional<model_checking::StateSet> target_states = std::nullopt);

    /**
     * Create a new reach node with the given set.
     *
     * @param set The set of states represented by this node.
     */
    explicit DynamicReachNode(sets::BaseSet set);

    /**
     * Create a copy of this node, replacing the set with the given set.
     *
     * @param set_replacement The new set to use.
     * @return The copied node with the new set.
     */
    [[nodiscard]] DynamicReachNode copy_with_set(sets::BaseSet set_replacement) const;

    /**
     * Create a copy of this node, replacing the set with the given set and the parent ids with the given parent ids.
     *
     * @param set_replacement The new set to use.
     * @param parent_replacement The new parent ids to use.
     * @return The copied node with the new set and parent ids.
     */
    [[nodiscard]] DynamicReachNode copy_with_set_and_parents(sets::BaseSet set_replacement,
                                                             std::unordered_set<size_t> parent_replacement) const;

    /**
     * Get a mutable reference to the set of this node.
     *
     * @return A mutable reference to the set of this node.
     * @throw std::logic_error If the set is not present.
     */
    [[nodiscard]] sets::BaseSet &get_set();

    /**
     * Get an immutable reference to the set of this node.
     *
     * @return An immutable reference to the set of this node.
     * @throw std::logic_error If the set is not present.
     */
    [[nodiscard]] const sets::BaseSet &get_set() const;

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

    /**
     * Get the current specification automaton states of this node.
     *
     * @return The current specification automaton states of this node.
     */
    [[nodiscard]] const model_checking::StateSet &get_current_automaton_states() const;

    /**
     * Set the current specification automaton states of this node.
     *
     * @param new_states The new specification automaton states.
     */
    void set_current_automaton_states(model_checking::StateSet new_states);

    /**
     * Create a copy of this node with the given set and automaton states.
     *
     * Will be called when the node takes a discrete transition.
     *
     * @param new_set The new set to use.
     * @param new_states The new automaton states to use.
     * @return The copied node with the new set and automaton states.
     */
    [[nodiscard]] DynamicReachNode transition_to(sets::BaseSet new_set, model_checking::StateSet new_states) const;

    /**
     * Get the hash code for the annotation with the given index.
     *
     * @tparam annotation_idx The annotation index to use.
     * @return The hash code for the annotation with the given index.
     */
    template <size_t annotation_idx>
        requires(annotation_idx == automaton_annotation)
    [[nodiscard]] size_t get_annotation_hash() const {
        if (!source_states.has_value() || !target_states.has_value()) {
            throw std::logic_error("Source and target states are not present.");
        }
        return boost::hash_value(std::tuple{source_states, target_states});
    }

    /**
     * Get the driving corridor group of this node.
     *
     * Only nodes with the same group can be considered part of the same connected component.
     *
     * @return The driving corridor group of this node.
     */
    [[nodiscard]] size_t get_driving_corridor_group() const {
        if (!source_states.has_value() || !target_states.has_value()) {
            // If no annotation is present, all nodes belong to the same group
            return 0;
        } else {
            return boost::hash_value(std::tuple{source_states, target_states});
        }
    }

    /**
     * Get the default repartitioning layer for this type of node.
     *
     * @return The default repartitioning layer for this type of node.
     */
    static std::shared_ptr<layers::Layer<DynamicReachNode>> get_default_repartitioner();
};

static_assert(concepts::BaseSetRepresented<DynamicReachNode>, "DynamicReachNode must be BaseSetRepresented");
static_assert(concepts::BaseSetInitializable<DynamicReachNode>, "DynamicReachNode must be BaseSetInitializable");
static_assert(concepts::TracksParents<DynamicReachNode>, "DynamicReachNode must be TracksParents");
static_assert(concepts::Propagatable<DynamicReachNode>, "DynamicReachNode must be Propagatable");
static_assert(concepts::CollisionCheckable<DynamicReachNode>, "DynamicReachNode must be CollisionCheckable");
static_assert(concepts::SemanticSplittable<DynamicReachNode>, "DynamicReachNode must be SemanticSplittable");
static_assert(concepts::Repartitionable<DynamicReachNode>, "DynamicReachNode must be Repartitionable");
static_assert(concepts::Annotated<DynamicReachNode, DynamicReachNode::automaton_annotation>,
              "DynamicReachNode must be Annotated with automaton states");
static_assert(concepts::HasDrivingCorridorGroup<DynamicReachNode>,
              "DynamicReachNode must have a driving corridor group");
static_assert(concepts::HasDefaultRepartitioner<DynamicReachNode>,
              "DynamicReachNode must have a default repartitioner");

} // namespace reach_flow::nodes
