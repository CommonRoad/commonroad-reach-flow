#pragma once

#include "cr_reach_flow/data_structure/reach_graph.hpp"
namespace reach_flow::post_processors {
template <typename T> class PostProcessor {
  public:
    PostProcessor() = default;
    virtual ~PostProcessor() = default;

    /**
     * Apply the post-processor to the reachability graph in-place.
     *
     * @param reach_graph The reachability graph to process.
     */
    virtual void process(reach_flow::data_structure::ReachGraph<T> &reach_graph) const = 0;
};
} // namespace reach_flow::post_processors
