#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::layers::propagation {
template <typename T> concept Propagatable = requires(T t) {
    { t.get_set() } -> std::convertible_to<reach_flow::sets::BaseSet &>;
};
} // namespace reach_flow::layers::propagation
