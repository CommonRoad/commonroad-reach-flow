#pragma once

#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <unordered_set>

namespace reach_flow::layers::repartition {
template <typename T> concept Repartitionable = requires(T t) {
    reach_flow::executors::TracksParents<T>;
    { t.get_set() } -> std::convertible_to<reach_flow::sets::BaseSet &>;
    {
        t.copy_with_set_and_parents(std::declval<reach_flow::sets::BaseSet>(),
                                    std::declval<std::unordered_set<size_t>>())
    } -> std::same_as<T>;
};
} // namespace reach_flow::layers::repartition
