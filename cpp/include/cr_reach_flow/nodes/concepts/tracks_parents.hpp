#pragma once

#include <unordered_set>

namespace reach_flow::nodes::concepts {
template <typename T>
concept TracksParents = requires(T t) {
    { t.get_parent_ids() } -> std::convertible_to<const std::unordered_set<std::size_t> &>;
    { t.set_parent_ids(std::declval<std::unordered_set<std::size_t>>()) } -> std::same_as<void>;
};
} // namespace reach_flow::nodes::concepts
