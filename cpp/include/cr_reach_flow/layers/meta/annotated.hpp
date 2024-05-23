#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::layers::meta {
template <typename T, size_t annotation_idx> concept Annotated = requires(T t) {
    { t.template get_annotation_hash<annotation_idx>() } -> std::convertible_to<size_t>;
};
} // namespace reach_flow::layers::meta
