#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::nodes {
template <typename T> concept BaseSetRepresented = requires(T t) {
    { t.get_set() } -> std::convertible_to<reach_flow::sets::BaseSet &>;
};
} // namespace reach_flow::nodes
