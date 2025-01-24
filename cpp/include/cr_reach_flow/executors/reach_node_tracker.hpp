#pragma once

#include "cr_reach_flow/reach_graph/reach_graph.hpp"

#include <memory>
#include <unordered_set>

namespace reach_flow::executors {
template <typename T> struct ReachNodeTracker {
    std::shared_ptr<T> node;
    std::unordered_set<typename reach_graph::ReachGraph<T>::Vertex> parent_vertices;
};
} // namespace reach_flow::executors
