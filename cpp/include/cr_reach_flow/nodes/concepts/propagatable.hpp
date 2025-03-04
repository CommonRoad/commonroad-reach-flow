#pragma once

#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"

namespace reach_flow::nodes::concepts {
template <typename T>
concept Propagatable = requires(T t) { BaseSetRepresented<T>; };
} // namespace reach_flow::nodes::concepts
