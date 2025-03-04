#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::nodes::concepts {
template <typename T>
concept BaseSetInitializable = requires(T t) {
    { T(std::declval<sets::BaseSet>()) } -> std::same_as<T>;
};
} // namespace reach_flow::nodes::concepts
