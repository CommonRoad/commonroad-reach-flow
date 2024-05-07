#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/repartition/repartitionable.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <optional>
#include <ranges>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace reach_flow::layers::repartition {

class PositionRepartitionerBase {
  private:
    const double grid_size{default_grid_size};
    const int num_threads{default_num_threads};

    /// p_discretized = (p_undiscretized - p_min) / size_grid
    /// floor for min values, and ceil for max values for over-approximation.
    std::vector<reach_flow::sets::Rectangle>
    discretize_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles, double global_x_min,
                          double global_y_min) const;

    /// p_undiscretized = p_discretized * size_grid + p_min
    std::vector<reach_flow::sets::Rectangle>
    undiscretize_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles, double global_x_min,
                            double global_y_min) const;

    /// E.g.: {0 : [1, 2], 1 : [3, 4]} = rectangle_0 from 1st vector overlaps with rectangles_1 and _2 from the 2nd
    /// vector; rectangle_1 from 1st vector overlaps with rectangles_3 and _4 from the 2nd vector.
    static std::unordered_map<size_t, std::vector<size_t>>
    create_adjacency_map(const std::vector<reach_flow::sets::Rectangle> &rectangles,
                         const std::vector<reach_flow::sets::BaseSet> &base_sets);

    /// Iterate through base sets that are adjacent to the drivable area, and cut the base sets down with position
    /// constraints from the drivable area. A non-empty intersected polygon imply that it is a valid base set and is
    /// considered as a parent of the rectangle (reachable from the node from which the base set is propagated).
    static std::optional<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>>
    create_base_set_from_adjacencies(const reach_flow::sets::Rectangle &rectangle,
                                     const std::vector<size_t> &idxs_adjacent,
                                     const std::vector<reach_flow::sets::BaseSet> &original_base_sets);

    /// *Steps*:
    /// 1. Obtain a list of vertical segments representing the contour of the union of the rectangles.
    /// 2. Create repartitioned rectangles from the list of vertical segments using sweep line algorithm.
    static std::vector<reach_flow::sets::Rectangle>
    repartition_rectangle(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles);

  protected:
    static constexpr double default_grid_size{0.2};
    static constexpr int default_num_threads{4};

    explicit PositionRepartitionerBase(double grid_size, int num_threads);

    /// *Steps*:
    /// 1. obtain the minimum lon/lat positions of the list of rectangles.
    /// 2. discretize rectangles
    /// 3. repartition the rectangles into a new list of rectangles.
    /// 4. restore the rectangles back to undiscretized ones.
    std::vector<reach_flow::sets::Rectangle>
    create_repartitioned_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles) const;

    /// *Steps*:
    /// 1. examine the adjacency of drivable area and the propagated base sets. They are considered adjacent if they
    ///    overlap in the position domain.
    /// 2. create a node from each drivable area and its adjacent propagated base sets.
    std::vector<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>>
    create_base_sets_with_parents(const std::vector<reach_flow::sets::Rectangle> &repartitioned_rectangles,
                                  const std::vector<reach_flow::sets::BaseSet> &original_base_sets) const;
};

template <Repartitionable T> class PositionRepartitioner : public Layer<T>, private PositionRepartitionerBase {
  public:
    explicit PositionRepartitioner(double grid_size = default_grid_size, int num_threads = default_num_threads);

    /**
     * Repartition the input node in the position domain. As this method takes only one node, it has no effect.
     *
     * @param time_step The current time step.
     * @param node The node to repartition.
     * @return Vector with the input node
     */
    std::vector<T> process([[maybe_unused]] int time_step, T &node) override;

    /**
     * Repartition the input nodes in the position domain.
     *
     * @param time_step The current time step.
     * @param nodes The nodes to repartition.
     * @return Vector with the input nodes
     */
    std::vector<T> process_all([[maybe_unused]] int time_step, std::vector<T> &nodes) override;
};

template <Repartitionable T> PositionRepartitioner<T>::PositionRepartitioner(double grid_size, int num_threads)
    : PositionRepartitionerBase(grid_size, num_threads) {}

template <Repartitionable T> std::vector<T> PositionRepartitioner<T>::process([[maybe_unused]] int time_step, T &node) {
    return {node};
}

template <Repartitionable T>
std::vector<T> PositionRepartitioner<T>::process_all([[maybe_unused]] int time_step, std::vector<T> &nodes) {
    using namespace std::views;
    auto _sets = nodes | transform([](auto &node) { return node.get_set(); });
    std::vector<reach_flow::sets::BaseSet> sets{_sets.begin(), _sets.end()};
    auto _position_rectangles =
        sets | transform([](const reach_flow::sets::BaseSet &set) { return set.position_rectangle(); });
    std::vector<reach_flow::sets::Rectangle> position_rectangles{_position_rectangles.begin(),
                                                                 _position_rectangles.end()};

    auto repartitioned_rectangles = create_repartitioned_rectangles(position_rectangles);
    auto base_sets_with_parents = create_base_sets_with_parents(repartitioned_rectangles, sets);
    std::vector<T> new_nodes;
    new_nodes.reserve(base_sets_with_parents.size());
    for (auto &[base_set, parent_ids] : base_sets_with_parents) {
        assert(!parent_ids.empty());
        std::unordered_set<size_t> parents;
        for (const auto &idx : parent_ids) {
            parents.insert(nodes[idx].get_parent_ids().begin(), nodes[idx].get_parent_ids().end());
        }
        auto new_node = nodes[parent_ids[0]].copy_with_set_and_parents(base_set, parents);
        new_nodes.emplace_back(new_node);
    }
    return new_nodes;
}

} // namespace reach_flow::layers::repartition
