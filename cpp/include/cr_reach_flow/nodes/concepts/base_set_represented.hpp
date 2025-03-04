#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::nodes::concepts {
template <typename T>
concept BaseSetRepresented = requires(T t, const T tc) {
    { t.get_set() } -> std::convertible_to<sets::BaseSet &>;
    { tc.get_set() } -> std::convertible_to<const sets::BaseSet &>;
};
} // namespace reach_flow::nodes::concepts
