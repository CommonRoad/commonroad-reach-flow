#pragma once

#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::initializers::base_set {
template <typename T>
concept BaseSetInitializable = requires(T t) {
    { T(std::declval<reach_flow::sets::BaseSet>()) } -> std::same_as<T>;
};
} // namespace reach_flow::initializers::base_set
