#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <ranges>

namespace reach_flow::executors {
template <typename T> concept BaseSetAndParents = TracksParents<T> && reach_flow::nodes::BaseSetRepresented<T>;

template <BaseSetAndParents T> class OtfCorridorExtractor : public ReachExecutor<T> {
  private:
    std::unordered_map<int, std::unordered_set<size_t>> processed_idxs;

    // Should be kept sorted by area in descending order
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<size_t>, double>>> connected_components;

    void update_connected_components(int time_step);

  public:
    OtfCorridorExtractor(
        std::shared_ptr<reach_flow::initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<reach_flow::layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>> post_processor = std::nullopt);

    void compute(int time_step) override;

    void compute(int start, int end) override;

    std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>
    extract_corridors(const std::shared_ptr<Shape> &shape = nullptr,
                      int max_corridors = std::numeric_limits<int>::max()) const;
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

    // Recompute connected components of the previous time step
    update_connected_components(time_step - 1);

    // Select the largest connected component of the previous time step that still has unprocessed nodes
    auto &prev_processed_idxs = processed_idxs[time_step - 1];
    const auto largest_cc_idxs_it =
        std::ranges::find_if_not(connected_components.at(time_step - 1), [&prev_processed_idxs](const auto &conn_comp) {
            return std::ranges::all_of(
                conn_comp.first, [&prev_processed_idxs](const auto &idx) { return prev_processed_idxs.contains(idx); });
        });
    if (largest_cc_idxs_it == connected_components.at(time_step - 1).end()) {
        // All nodes are already processed
        return;
    }
    const auto &largest_cc_idxs = largest_cc_idxs_it->first;

    // Deep copy of the unprocessed nodes in the largest connected component
    const auto &prev_nodes = this->nodes_over_time.at(time_step - 1);
    std::vector<T> new_nodes;
    new_nodes.reserve(prev_nodes.size());
    for (size_t i = 0; i < prev_nodes.size(); ++i) {
        if (!largest_cc_idxs.contains(i) || prev_processed_idxs.contains(i)) {
            continue;
        }
        // Copy node
        auto new_node = *prev_nodes[i];
        auto &parents = new_node.get_parent_ids();
        parents.clear();
        parents.emplace(i);
        new_nodes.emplace_back(std::move(new_node));
        // Mark node as processed
        prev_processed_idxs.emplace(i);
    }

    // Process the nodes using the processing layer
    auto processed = this->layer->process_all(time_step, new_nodes, false);

    auto &cur_nodes = this->nodes_over_time[time_step];
    cur_nodes.reserve(cur_nodes.size() + processed.size());
    // It is important to use a back_inserter here!
    // Otherwise, the indices stored for the processed nodes and connected components will become wrong
    std::ranges::move(processed | std::views::transform([](auto node) { return std::make_shared<T>(std::move(node)); }),
                      std::back_inserter(cur_nodes));
}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute(int start, int end) {
    // TODO: Every time compute is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component)

    // Select start time step as largest time step for which the preceding step still has unprocessed nodes
    auto start_time_step = start;
    for (auto step = end; step >= start; --step) {
        if (processed_idxs[step - 1].size() < this->nodes_over_time[step - 1].size()) {
            start_time_step = step;
            break;
        }
    }

    // Perform one full run from the selected start time
    for (auto step = start_time_step; step <= end; ++step) {
        compute(step);
    }
}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::update_connected_components(int time_step) {
    // TODO: Maybe it is possible to speed up the computation of the connected components using the previous results

    // Compute connected components on drivable area rectangles
    const auto &nodes = this->nodes_over_time.at(time_step);
    auto rectangles_ =
        nodes | std::views::transform([](const auto &node) { return node->get_set().position_rectangle(); });
    std::vector<reach_flow::sets::Rectangle> rectangles{rectangles_.begin(), rectangles_.end()};
    auto conn_comps = reach_flow::sets::Rectangle::connected_components(rectangles);

    // Compute the area of connected components
    auto conn_comps_area_ = conn_comps | std::views::transform([&rectangles](const auto &comp) {
                                auto area = 0.0;
                                for (const auto &idx : comp) {
                                    area += rectangles.at(idx).area();
                                }
                                return std::make_pair(comp, area);
                            });
    auto conn_comps_area =
        std::vector<std::pair<std::unordered_set<size_t>, double>>{conn_comps_area_.begin(), conn_comps_area_.end()};

    // Sort connected components by area in descending order
    std::ranges::sort(conn_comps_area, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    connected_components[time_step] = std::move(conn_comps_area);
}

template <BaseSetAndParents T> std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>
OtfCorridorExtractor<T>::extract_corridors(const std::shared_ptr<Shape> &shape, int max_corridors) const {
    // TODO: Maybe we can reuse the connected components here
    auto driving_corridor_extractor = reach_flow::driving_corridor::DrivingCorridorExtractor<T>{};
    auto reach_graph = this->create_reach_graph();
    // TODO: Filter out driving corridors that we already returned previously
    return driving_corridor_extractor.extract(reach_graph, shape, max_corridors);
}

} // namespace reach_flow::executors
