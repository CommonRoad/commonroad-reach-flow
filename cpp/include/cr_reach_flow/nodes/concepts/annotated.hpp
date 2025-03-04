#pragma once

#include <concepts>

namespace reach_flow::nodes::concepts {
template <typename T, std::size_t annotation_idx>
concept Annotated = requires(T t) {
    { t.template get_annotation_hash<annotation_idx>() } -> std::convertible_to<std::size_t>;
};
} // namespace reach_flow::nodes::concepts
