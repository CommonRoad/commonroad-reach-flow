#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::nodes::concepts {
template <typename T>
concept SemanticSplittable = requires(T t) {
    requires BaseSetRepresented<T>;
    { t.transition_to(std::declval<sets::BaseSet>(), std::declval<model_checking::AutStateSet>()) } -> std::same_as<T>;
    { t.get_current_automaton_states() } -> std::convertible_to<const model_checking::AutStateSet &>;
    { t.set_current_automaton_states(std::declval<model_checking::AutStateSet>()) } -> std::same_as<void>;
};
} // namespace reach_flow::nodes::concepts
