#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"

#include "cr_reach_flow/layers/repartition/helper/sweep_line.hpp"

#include <algorithm>
#include <cmath>

using namespace reach_flow::layers::repartition;

PositionRepartitionerBase::PositionRepartitionerBase(double grid_size, int num_threads)
    : grid_size(grid_size), num_threads(num_threads) {}

/// *Steps*:
/// 1. obtain the minimum lon/lat positions of the list of rectangles.
/// 2. discretize rectangles
/// 3. repartition the rectangles into a new list of rectangles.
/// 4. restore the rectangles back to undiscretized ones.
std::vector<reach_flow::sets::Rectangle> PositionRepartitionerBase::create_repartitioned_rectangles(
    const std::vector<reach_flow::sets::Rectangle> &vec_rectangles) const {
    if (vec_rectangles.size() <= 1) {
        return vec_rectangles;
    }

    auto x_min =
        std::ranges::min(vec_rectangles | std::views::transform([](auto const &rectangle) { return rectangle.x_min; }));
    auto y_min =
        std::ranges::min(vec_rectangles | std::views::transform([](auto const &rectangle) { return rectangle.y_min; }));

    auto vec_rectangles_discretized = discretize_rectangles(vec_rectangles, x_min, y_min);

    auto vec_rectangles_repartitioned = repartition_rectangle(vec_rectangles_discretized);

    auto vec_rectangles_undiscretized = undiscretize_rectangles(vec_rectangles_repartitioned, x_min, y_min);

    return vec_rectangles_undiscretized;
}

/// p_discretized = (p_undiscretized - p_min) / size_grid
/// floor for min values, and ceil for max values for over-approximation.
std::vector<reach_flow::sets::Rectangle>
PositionRepartitionerBase::discretize_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles,
                                                 double global_x_min, double global_y_min) const {
    std::vector<reach_flow::sets::Rectangle> vec_rectangles_discretized;
    vec_rectangles_discretized.reserve(vec_rectangles.size());

    for (auto const &rectangle : vec_rectangles) {
        auto x_min = floor((rectangle.x_min - global_x_min) / grid_size);
        auto y_min = floor((rectangle.y_min - global_y_min) / grid_size);
        auto x_max = ceil((rectangle.x_max - global_x_min) / grid_size);
        auto y_max = ceil((rectangle.y_max - global_y_min) / grid_size);

        vec_rectangles_discretized.emplace_back(x_min, y_min, x_max, y_max);
    }

    return vec_rectangles_discretized;
}

/// p_undiscretized = p_discretized * size_grid + p_min
std::vector<reach_flow::sets::Rectangle>
PositionRepartitionerBase::undiscretize_rectangles(const std::vector<reach_flow::sets::Rectangle> &vec_rectangles,
                                                   double global_x_min, double global_y_min) const {
    std::vector<reach_flow::sets::Rectangle> vec_rectangles_undiscretized;
    vec_rectangles_undiscretized.reserve(vec_rectangles.size());

    for (auto const &rectangle : vec_rectangles) {
        auto x_min = rectangle.x_min * grid_size + global_x_min;
        auto y_min = rectangle.y_min * grid_size + global_y_min;
        auto x_max = rectangle.x_max * grid_size + global_x_min;
        auto y_max = rectangle.y_max * grid_size + global_y_min;

        vec_rectangles_undiscretized.emplace_back(x_min, y_min, x_max, y_max);
    }

    return vec_rectangles_undiscretized;
}

/// *Steps*:
/// 1. Obtain a list of vertical segments representing the contour of the union of the rectangles.
/// 2. Create repartitioned rectangles from the list of vertical segments using sweep line algorithm.
std::vector<reach_flow::sets::Rectangle>
PositionRepartitionerBase::repartition_rectangle(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles) {
    // Step 1
    auto vec_segments_vertical = helper::SweepLine::obtain_vertical_segments_from_rectangles(vec_rectangles);

    // Step 2
    auto vec_rectangles_repartitioned =
        helper::SweepLine::create_rectangles_from_vertical_segments(vec_segments_vertical);

    return vec_rectangles_repartitioned;
}

std::unordered_map<size_t, std::vector<size_t>>
PositionRepartitionerBase::create_adjacency_map(const std::vector<reach_flow::sets::Rectangle> &rectangles,
                                                const std::vector<reach_flow::sets::BaseSet> &base_sets) {
    std::unordered_map<size_t, std::vector<size_t>> adjacency_map;
    adjacency_map.reserve(rectangles.size());
    for (size_t idx_rect = 0; idx_rect < rectangles.size(); idx_rect++) {
        for (size_t idx_bs = 0; idx_bs < base_sets.size(); idx_bs++) {
            if (rectangles[idx_rect].intersects(base_sets[idx_bs].position_rectangle())) {
                adjacency_map[idx_rect].emplace_back(idx_bs);
            }
        }
    }
    return adjacency_map;
}

std::optional<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>>
PositionRepartitionerBase::create_base_set_from_adjacencies(
    const reach_flow::sets::Rectangle &rectangle, const std::vector<size_t> &idxs_adjacent,
    const std::vector<reach_flow::sets::BaseSet> &original_base_sets) {
    std::vector<size_t> parents;
    parents.reserve(idxs_adjacent.size());
    std::vector<reach_flow::sets::BaseSet> to_unify;
    to_unify.reserve(idxs_adjacent.size());

    // iterate through each of the adjacent base sets
    for (auto idx_base_set_adjacent : idxs_adjacent) {
        auto adjacent_base_set_copy = original_base_sets[idx_base_set_adjacent];

        // cut down to position range of the drivable area rectangle
        adjacent_base_set_copy.clamp_p_lon_max(rectangle.x_max);
        adjacent_base_set_copy.clamp_p_lon_min(rectangle.x_min);
        adjacent_base_set_copy.clamp_p_lat_max(rectangle.y_max);
        adjacent_base_set_copy.clamp_p_lat_min(rectangle.y_min);

        if (!adjacent_base_set_copy.empty()) {
            to_unify.push_back(std::move(adjacent_base_set_copy));
            parents.push_back(idx_base_set_adjacent);
        }
    }

    if (to_unify.empty()) {
        return std::nullopt;
    }

    auto unified = reach_flow::sets::BaseSet::convex_union(std::move(to_unify));
    return {{unified, parents}};
}

std::vector<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>>
PositionRepartitionerBase::create_base_sets_with_parents(
    const std::vector<reach_flow::sets::Rectangle> &repartitioned_rectangles,
    const std::vector<reach_flow::sets::BaseSet> &original_base_sets) const {
    auto adjacency_map = create_adjacency_map(repartitioned_rectangles, original_base_sets);

    std::vector<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>> new_base_sets_with_parents;
    new_base_sets_with_parents.reserve(adjacency_map.size());

    auto idx_upper_bound = repartitioned_rectangles.size();
    // rough estimate for nodes processed by each thread
    auto reserve_size = adjacency_map.size() / static_cast<size_t>(num_threads);
#pragma omp parallel num_threads(num_threads) default(none)                                                            \
    shared(adjacency_map, repartitioned_rectangles, original_base_sets, new_base_sets_with_parents, std::ranges::move) \
    firstprivate(reserve_size, idx_upper_bound)
    {
        std::vector<std::tuple<reach_flow::sets::BaseSet, std::vector<size_t>>> local_new_base_sets_with_parents;
        local_new_base_sets_with_parents.reserve(reserve_size);

#pragma omp for nowait
        for (size_t idx_repartitioned = 0; idx_repartitioned < idx_upper_bound; idx_repartitioned++) {
            if (!adjacency_map.contains(idx_repartitioned)) {
                continue;
            }
            const auto &idxs_original = adjacency_map.at(idx_repartitioned);
            auto base_set_with_parents = create_base_set_from_adjacencies(repartitioned_rectangles[idx_repartitioned],
                                                                          idxs_original, original_base_sets);
            if (base_set_with_parents.has_value()) {
                local_new_base_sets_with_parents.push_back(std::move(base_set_with_parents.value()));
            }
        }
#pragma omp critical
        std::ranges::move(local_new_base_sets_with_parents, std::back_inserter(new_base_sets_with_parents));
    }

    return new_base_sets_with_parents;
}
