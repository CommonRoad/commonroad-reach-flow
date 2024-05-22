#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::layers::semantic {
template <typename T> concept SemanticSplittable = requires(T t) {
    { t.get_set() } -> std::convertible_to<reach_flow::sets::BaseSet &>;
    {
        t.transition_to(std::declval<reach_flow::sets::BaseSet>(), std::declval<reach_flow::model_checking::StateSet>())
    } -> std::same_as<T>;
    { t.get_current_automaton_states() } -> std::convertible_to<const reach_flow::model_checking::StateSet &>;
    { t.set_current_automaton_states(std::declval<reach_flow::model_checking::StateSet>()) } -> std::same_as<void>;
};
} // namespace reach_flow::layers::semantic
