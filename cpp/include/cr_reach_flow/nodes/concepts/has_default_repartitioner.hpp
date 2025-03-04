#pragma once

#include "cr_reach_flow/layers/layer.hpp"

#include <memory>

namespace reach_flow::nodes::concepts {
template <typename T>
concept HasDefaultRepartitioner = requires() {
    { T::get_default_repartitioner() } -> std::same_as<std::shared_ptr<layers::Layer<T>>>;
};
} // namespace reach_flow::nodes::concepts
