#pragma once

#include "cr_reach_flow/post_processors/post_processor.hpp"

#include <memory>

namespace reach_flow::post_processors::meta {
template <typename T> class Sequential : public PostProcessor<T> {
  private:
    std::vector<std::shared_ptr<PostProcessor<T>>> post_processors;

  public:
    /**
     * Create a post-processor that processes the reachability graph sequentially with all given post-processors.
     *
     * @param post_processors The post-processors to apply.
     */
    explicit Sequential(std::vector<std::shared_ptr<PostProcessor<T>>> post_processors);

    /**
     * Apply the stored post-processors to the reachability graph in sequence.
     *
     * @param reach_graph The reachability graph to process.
     */
    void process(reach_flow::data_structure::ReachGraph<T> &reach_graph) const override;
};

template <typename T> Sequential<T>::Sequential(std::vector<std::shared_ptr<PostProcessor<T>>> post_processors)
    : post_processors(std::move(post_processors)) {}

template <typename T> void Sequential<T>::process(reach_flow::data_structure::ReachGraph<T> &reach_graph) const {
    for (auto &post_processor : post_processors) {
        post_processor->process(reach_graph);
    }
}

} // namespace reach_flow::post_processors::meta
