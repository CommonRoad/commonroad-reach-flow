#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

#include <unordered_set>

namespace reach_flow::layers::repartition {
template <typename T> concept Repartitionable = requires(T t) {
    { t.get_set() } -> std::convertible_to<reach_flow::sets::BaseSet &>;
    { t.get_parent_ids() } -> std::convertible_to<const std::unordered_set<size_t> &>;
    {
        t.copy_with_set_and_parents(std::declval<reach_flow::sets::BaseSet>(),
                                    std::declval<std::unordered_set<size_t>>())
    } -> std::same_as<T>;
};
} // namespace reach_flow::layers::repartition
