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
    using Vertex = reach_flow::reach_graph::ReachGraph<T>::Vertex;

    std::unordered_map<int, std::unordered_set<Vertex>> processed_vertices;

    // Should be kept sorted by area in descending order
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<Vertex>, double>>> connected_components;

    std::unordered_map<int, bool> are_conn_comps_updated;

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
    if (!this->computed_time_steps.contains(time_step - 1)) {
        throw std::invalid_argument("Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
                                    ") are not computed yet. Call initialize() to compute the initial reachable sets.");
    }

    // Recompute connected components of the previous time step
    update_connected_components(time_step - 1);

    // Select the largest connected component of the previous time step that still has unprocessed nodes
    auto &prev_processed_vertices = processed_vertices[time_step - 1];
    const auto largest_cc_it = std::ranges::find_if_not(
        connected_components.at(time_step - 1), [&prev_processed_vertices](const auto &conn_comp) {
            return std::ranges::all_of(conn_comp.first, [&prev_processed_vertices](const auto &idx) {
                return prev_processed_vertices.contains(idx);
            });
        });
    if (largest_cc_it == connected_components.at(time_step - 1).end()) {
        // All nodes are already processed
        return;
    }
    const auto &largest_cc_vertices = largest_cc_it->first;

    // Only nodes in the largest connected component that were not yet processed are relevant
    auto relevant_vertices_ = largest_cc_vertices | std::views::filter([&prev_processed_vertices](const auto &idx) {
                                  return !prev_processed_vertices.contains(idx);
                              });
    std::vector<Vertex> relevant_vertices{relevant_vertices_.begin(), relevant_vertices_.end()};

    // Deep copy of the relevant nodes
    std::vector<T> new_nodes;
    new_nodes.reserve(relevant_vertices.size());
    for (size_t i = 0; i < relevant_vertices.size(); ++i) {
        // Copy node
        auto new_node = *(this->reach_graph[relevant_vertices[i]].second);
        auto &parents = new_node.get_parent_ids();
        parents.clear();
        parents.emplace(i);
        new_nodes.emplace_back(std::move(new_node));
        // Mark node as processed
        prev_processed_vertices.emplace(relevant_vertices[i]);
    }

    // Process the nodes using the processing layer
    auto processed = this->layer->process_all(time_step, new_nodes, false);

    auto vertices = this->reach_graph.add_nodes(time_step, std::move(processed));
    for (const auto &vert : vertices) {
        for (const auto &parent_id : this->reach_graph[vert].second->get_parent_ids()) {
            this->reach_graph.add_edge(relevant_vertices[parent_id], vert);
        }
    }
    if (!vertices.empty()) {
        // Invalidate connected components, if there are new nodes
        are_conn_comps_updated[time_step] = false;
    }

    this->computed_time_steps.emplace(time_step);
}

template <BaseSetAndParents T> void OtfCorridorExtractor<T>::compute(int start, int end) {
    // TODO: Every time compute is called, we need to select a starting point for the process
    // Initially, this will be the initial set at the initial time step
    // However, later we can start at any time step (selecting the one that seems most promising, e.g., the one with the
    // largest connected component)

    // Select start time step as largest time step for which the preceding step still has unprocessed nodes
    auto start_time_step = start;
    for (auto step = end; step >= start; --step) {
        if (processed_vertices[step - 1].size() < this->reach_graph.get_vertices_at_step(step - 1).size()) {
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
    if (are_conn_comps_updated.contains(time_step) && are_conn_comps_updated.at(time_step)) {
        return;
    }

    // TODO: Maybe it is possible to speed up the computation of the connected components using the previous results

    // Compute connected components on drivable area rectangles
    const auto &vertices = this->reach_graph.get_vertices_at_step(time_step);
    auto rectangles_ = vertices | std::views::transform([this](const auto &vertex) {
                           return this->reach_graph[vertex].second->get_set().position_rectangle();
                       });
    std::vector<reach_flow::sets::Rectangle> rectangles{rectangles_.begin(), rectangles_.end()};
    auto conn_comps = reach_flow::sets::Rectangle::connected_components(rectangles);

    // Compute the area of connected components
    auto conn_comps_area_ =
        conn_comps | std::views::transform([&rectangles, &vertices](const auto &comp) {
            auto area = 0.0;
            for (const auto &idx : comp) {
                area += rectangles.at(idx).area();
            }
            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, area);
        });
    auto conn_comps_area =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{conn_comps_area_.begin(), conn_comps_area_.end()};

    // Sort connected components by area in descending order
    std::ranges::sort(conn_comps_area, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    connected_components[time_step] = std::move(conn_comps_area);
    are_conn_comps_updated[time_step] = true;
}

template <BaseSetAndParents T> std::vector<reach_flow::driving_corridor::DrivingCorridor<T>>
OtfCorridorExtractor<T>::extract_corridors(const std::shared_ptr<Shape> &shape, int max_corridors) const {
    // TODO: Maybe we can reuse the connected components here
    auto driving_corridor_extractor = reach_flow::driving_corridor::DrivingCorridorExtractor<T>{};
    auto reach_graph = this->get_post_processed_reach_graph();
    // TODO: Filter out driving corridors that we already returned previously?
    return driving_corridor_extractor.extract(reach_graph, shape, max_corridors);
}

} // namespace reach_flow::executors
