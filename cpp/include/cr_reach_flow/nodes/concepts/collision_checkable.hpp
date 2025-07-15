#pragma once

#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::nodes::concepts {
template <typename T>
concept CollisionCheckable = requires(T t) {
    requires BaseSetRepresented<T>;
    { t.copy_with_set(std::declval<sets::BaseSet>()) } -> std::same_as<T>;
};
} // namespace reach_flow::nodes::concepts
