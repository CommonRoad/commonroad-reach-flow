#pragma once

#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/nodes/concepts/tracks_parents.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <unordered_set>

namespace reach_flow::nodes::concepts {
template <typename T>
concept Repartitionable = requires(T t) {
    requires TracksParents<T>;
    requires BaseSetRepresented<T>;
    {
        t.copy_with_set_and_parents(std::declval<sets::BaseSet>(), std::declval<std::unordered_set<size_t>>())
    } -> std::same_as<T>;
};
} // namespace reach_flow::nodes::concepts
