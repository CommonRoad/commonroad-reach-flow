#pragma once

#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"

#include <ranges>

namespace reach_flow::executors {
template <typename T> concept BaseSetAndParents = TracksParents<T> && reach_flow::nodes::BaseSetRepresented<T>;

template <BaseSetAndParents T> class OtfCorridorExtractor : public ReachExecutor<T> {
  public:
    OtfCorridorExtractor(
        std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>> post_processor = std::nullopt);

    void compute(int time_step) override;

    std::pair<std::vector<T>, std::vector<T>> select_nodes(std::vector<T> nodes) const;
};

template <BaseSetAndParents T> OtfCorridorExtractor<T>::OtfCorridorExtractor(
    std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
    std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer,
    std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>> post_processor)
    : ReachExecutor<T>(initializer, processing_layer, post_processor) {}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute(int time_step) {
    if (this->nodes_over_time.find(time_step - 1) == this->nodes_over_time.end()) {
        throw std::invalid_argument("Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
                                    ") are not computed yet. Call initialize() to compute the initial reachable sets.");
    }

    const auto &previous_nodes = this->nodes_over_time.at(time_step - 1);

    // Every time compute is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component) As an early implementation, we can just do depth-first search, so select the largest
    // time step that has unprocessed nodes

    // Required data structures
    // - Map of time step to vector of nodes (vector of shared_ptr<T>)
    // - Map of time step to indices of unprocessed nodes (unordered_set of size_t)
    // - Map of time step to connected components with area (vector of tuple of unordered_set of size_t and double),
    // keep sorted by area Make sure that indices remain stable, i.e., only insert at the back of the node vector
    // (otherwise connected components are screwed up) We could also try immediately filling a reach graph

    // Select nodes for processing
    // Selection will require computing the connected components --> we should probably also store these
    // Maybe it is possible to speed up the computation of the connected components using the previous results
    // Only nodes that are not processed yet should be selected

    // Process selected nodes and mark them as processed

    // There should be a method like get_corridors that returns the driving corridors computed so far --> use the stored
    // connected components for this Get corridors could create the current reach graph, apply post-processing, and run
    // the standard driving corridor extractor Intended usage will look like compute() get_corridors()
    // dispatch_planner(corridor)
    // compute()
    // ...

    // Deep copy of the previous sets
    std::vector<T> new_nodes;
    new_nodes.reserve(previous_nodes.size());
    for (size_t i = 0; i < previous_nodes.size(); ++i) {
        // Copy node
        auto new_node = *previous_nodes[i];
        auto &parents = new_node.get_parent_ids();
        parents.clear();
        parents.emplace(i);
        new_nodes.emplace_back(std::move(new_node));
    }

    auto processed = this->layer->process_all(time_step, new_nodes, false);

    processed = select_nodes(std::move(processed)).first;

    this->nodes_over_time[time_step].clear(); // Overwrite previously computed sets, if any
    this->nodes_over_time[time_step].reserve(processed.size());
    std::ranges::move(processed | std::views::transform([](auto node) { return std::make_shared<T>(std::move(node)); }),
                      std::back_inserter(this->nodes_over_time[time_step]));
}

template <BaseSetAndParents T>
std::pair<std::vector<T>, std::vector<T>> OtfCorridorExtractor<T>::select_nodes(std::vector<T> nodes) const {
    // Compute connected components
    auto rectangles_ =
        nodes | std::views::transform([](const auto &node) { return node.get_set().position_rectangle(); });
    std::vector<reach_flow::sets::Rectangle> rectangles{rectangles_.begin(), rectangles_.end()};
    auto rect_conn_comps = reach_flow::sets::Rectangle::connected_components(rectangles);

    // Select largest connected component
    auto max_area_conn_comp =
        std::ranges::max(rect_conn_comps | std::views::transform([&rectangles](const auto &comp) {
                             auto area = 0.0;
                             for (const auto &idx : comp) {
                                 area += rectangles.at(idx).area();
                             }
                             return std::make_pair(comp, area);
                         }),
                         [](const auto &lhs, const auto &rhs) { return lhs.second < rhs.second; });

    std::vector<T> selected;
    selected.reserve(max_area_conn_comp.first.size());
    std::vector<T> remaining;
    remaining.reserve(nodes.size() - max_area_conn_comp.first.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
        auto &node = nodes[i];
        if (max_area_conn_comp.first.contains(i)) {
            selected.emplace_back(std::move(node));
        } else {
            remaining.emplace_back(std::move(node));
        }
    }
    return {selected, remaining};
}

} // namespace reach_flow::executors
