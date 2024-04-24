#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::layers::collision {
template <typename T> concept CollisionCheckable = requires(T t) {
    { t.get_set() } -> std::convertible_to<reach_flow::sets::BaseSet &>;
    { t.copy_with_set(std::declval<reach_flow::sets::BaseSet>()) } -> std::same_as<T>;
};
} // namespace reach_flow::layers::collision
