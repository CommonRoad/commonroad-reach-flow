#pragma once

#include <concepts>

namespace reach_flow::driving_corridor {
template <typename T>
concept HasDrivingCorridorGroup = requires(T t) {
    { t.get_driving_corridor_group() } -> std::convertible_to<std::size_t>;
};
} // namespace reach_flow::driving_corridor
