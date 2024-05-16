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

    /**
     * Transforms the rectangle bounds to a grid with a fixed grid size.
     * The discretized rectangles always overapproximate the original rectangles.
     *
     * @param vec_rectangles The rectangles to discretize.
     * @param global_x_min The minimum x coordinate of all rectangles.
     * @param global_y_min The minimum y coordinate of all rectangles.
     * @return The discretized rectangles.
     */
    std::vector<reach_flow::sets::Rectangle>
    discretize_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles, double global_x_min,
                          double global_y_min) const;

    /**
     * Merge and repartition the given rectangles using a sweep line algorithm.
     *
     * @param vec_rectangles The rectangles to repartition.
     * @return The repartitioned rectangles.
     */
    static std::vector<reach_flow::sets::Rectangle>
    repartition_rectangle(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles);

    /**
     * Restores the original rectangle bounds from the discretized grid.
     *
     * @param vec_rectangles The rectangles on the grid.
     * @param global_x_min The minimum x coordinate of all rectangles (before discretization).
     * @param global_y_min The minimum y coordinate of all rectangles (before discretization).
     * @return The rectangles transformed to the original coordinate system.
     */
    std::vector<reach_flow::sets::Rectangle>
    undiscretize_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles, double global_x_min,
                            double global_y_min) const;

    /**
     * Determine the adjacency of the rectangles and the base sets.
     * A rectangle is considered adjacent to a base set if the rectangle overlaps with the position rectangle of the
     * base set.
     *
     * @param rectangles The rectangles.
     * @param base_sets The base sets.
     * @return Map of indices of the rectangles to the indices of the adjacent base sets.
     *        The indices are indices in the input vectors.
     */
    static std::unordered_map<size_t, std::vector<size_t>>
    create_adjacency_map(const std::vector<reach_flow::sets::Rectangle> &rectangles,
                         const std::vector<reach_flow::sets::BaseSet> &base_sets);

    /**
     * Create a base set from a rectangle and its adjacent base sets.
     *
     * @param rectangle The rectangle.
     * @param idxs_adjacent The indices (into original_base_sets) of the adjacent base sets.
     * @param original_base_sets The original base sets.
     * @return The new base set and the indices of the original base sets that are combined in the new base set.
     *        If the new base set is empty, std::nullopt is returned.
     */
    static std::optional<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>>
    create_base_set_from_adjacencies(const reach_flow::sets::Rectangle &rectangle,
                                     const std::vector<size_t> &idxs_adjacent,
                                     const std::vector<reach_flow::sets::BaseSet> &original_base_sets);

  protected:
    static constexpr double default_grid_size{0.2};
    static constexpr int default_num_threads{4};

    /**
     * Emit a warning that processing a single node has no effect.
     */
    static void warn_single_node();

  public:
    /**
     * Constructor.
     *
     * @param grid_size The size of the discrete grid used for repartitioning.
     * @param num_threads The number of OpenMP threads to use.
     */
    explicit PositionRepartitionerBase(double grid_size, int num_threads);

    /**
     * Merges and repartitions the given rectangles in order to use as few rectangles as possible.
     *
     * @param vec_rectangles The rectangles to repartition.
     * @return The repartitioned rectangles.
     */
    std::vector<reach_flow::sets::Rectangle>
    create_repartitioned_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles) const;

    /**
     * Create base sets from the repartitioned rectangles by restoring the velocity information.
     * The base set for each rectangle combines the velocity information of all original base sets that overlap with
     * the rectangle in the position domain.
     *
     * @param repartitioned_rectangles The repartitioned rectangles.
     * @param original_base_sets The original base sets used to restore the velocity information.
     * @return New base sets with the indices of the original base sets that are combined in the new base set.
     */
    std::vector<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>>
    create_base_sets_with_parents(const std::vector<reach_flow::sets::Rectangle> &repartitioned_rectangles,
                                  const std::vector<reach_flow::sets::BaseSet> &original_base_sets) const;
};

template <Repartitionable T> class PositionRepartitioner : public Layer<T>, private PositionRepartitionerBase {
  public:
    /**
     * Create a position repartitioner layer with the given grid size and number of threads.
     *
     * @param grid_size The size of the discrete grid used for repartitioning.
     * @param num_threads The number of OpenMP threads to use.
     */
    explicit PositionRepartitioner(double grid_size = default_grid_size, int num_threads = default_num_threads);

    /**
     * Repartition the input node in the position domain. As this method takes only one node, it has no effect.
     *
     * @param time_step The current time step (irrelevant for this layer).
     * @param node The node to repartition.
     * @param initialize Irrelevant for this layer.
     * @return Vector with the repartitioned nodes.
     */
    std::vector<T> process([[maybe_unused]] int time_step, T &node, [[maybe_unused]] bool initialize = false) override;

    /**
     * Repartition the input nodes in the position domain to reduce the number of nodes needed.
     *
     * @param time_step The current time step (irrelevant for this layer).
     * @param nodes The nodes to repartition.
     * @param initialize Irrelevant for this layer.
     * @return Vector with the repartitioned nodes.
     */
    std::vector<T> process_all([[maybe_unused]] int time_step, std::vector<T> &nodes,
                               [[maybe_unused]] bool initialize = false) override;
};

template <Repartitionable T> PositionRepartitioner<T>::PositionRepartitioner(double grid_size, int num_threads)
    : PositionRepartitionerBase(grid_size, num_threads) {}

template <Repartitionable T> std::vector<T> PositionRepartitioner<T>::process([[maybe_unused]] int time_step, T &node,
                                                                              [[maybe_unused]] bool initialize) {
    warn_single_node();
    return {node};
}

template <Repartitionable T> std::vector<T> PositionRepartitioner<T>::process_all([[maybe_unused]] int time_step,
                                                                                  std::vector<T> &nodes,
                                                                                  [[maybe_unused]] bool initialize) {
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
