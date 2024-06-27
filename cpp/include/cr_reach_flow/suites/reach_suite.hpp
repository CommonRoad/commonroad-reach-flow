#pragma once

#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"

#include <memory>

namespace reach_flow::suites {
template <typename T> struct ReachSuite {
    std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer;
    std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer;
    std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>> post_processor;
};
} // namespace reach_flow::suites
