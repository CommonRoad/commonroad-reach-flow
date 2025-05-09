#include "cr_reach_flow/layers/collision/collision_filter.hpp"

#include "cr_reach_flow/collision_checker/conversion.hpp"

#include <cmath>

using namespace reach_flow::layers::collision;
namespace conversion = reach_flow::collision_checker::conversion;

CollisionFilterBase::CollisionFilterBase(::collision::CollisionCheckerPtr collision_checker,
                                         const double terminal_radius, const int num_threads)
    : terminal_radius_squared(terminal_radius * terminal_radius), collision_checker(std::move(collision_checker)),
      num_threads(num_threads) {}

double CollisionFilterBase::diagonal_squared(const ::collision::RectangleAABB &rectangle) {
    return 4 * pow(rectangle.r_x(), 2) + 4 * pow(rectangle.r_y(), 2);
}

std::tuple<::collision::RectangleAABBPtr, ::collision::RectangleAABBPtr>
CollisionFilterBase::split_rectangle_into_two(::collision::RectangleAABBPtr const &rectangle) {
    ::collision::RectangleAABBPtr rectangle_split_a;
    ::collision::RectangleAABBPtr rectangle_split_b;

    if (rectangle->r_x() > rectangle->r_y()) {
        auto rx_half = rectangle->r_x() / 2;
        rectangle_split_a = std::make_shared<::collision::RectangleAABB>(
            rx_half, rectangle->r_y(), Eigen::Vector2d(rectangle->center_x() - rx_half, rectangle->center_y()));
        rectangle_split_b = std::make_shared<::collision::RectangleAABB>(
            rx_half, rectangle->r_y(), Eigen::Vector2d(rectangle->center_x() + rx_half, rectangle->center_y()));
    } else {
        auto ry_half = rectangle->r_y() / 2;
        rectangle_split_a = std::make_shared<::collision::RectangleAABB>(
            rectangle->r_x(), ry_half, Eigen::Vector2d(rectangle->center_x(), rectangle->center_y() - ry_half));
        rectangle_split_b = std::make_shared<::collision::RectangleAABB>(
            rectangle->r_x(), ry_half, Eigen::Vector2d(rectangle->center_x(), rectangle->center_y() + ry_half));
    }

    return {rectangle_split_a, rectangle_split_b};
}

void CollisionFilterBase::create_collision_free_rectangles(
    const ::collision::CollisionChecker &sliced_collision_checker, const ::collision::RectangleAABBPtr &rectangle,
    std::vector<::collision::RectangleAABBPtr> &output) {
    if (!sliced_collision_checker.collide(rectangle)) {
        // case 1: rectangle does not collide --> insert it in the output
        output.push_back(rectangle);
        return;
    }

    if (diagonal_squared(*rectangle) < terminal_radius_squared) {
        // case 2: the diagonal is smaller than the terminal radius --> do nothing
        return;
    }

    // case 3: colliding but diagonal is long enough --> split into two halves and process in sub-tasks
    const auto rectangles = split_rectangle_into_two(rectangle);
    const auto rectangle_split_a = std::get<0>(rectangles);
    const auto rectangle_split_b = std::get<1>(rectangles);

    create_collision_free_rectangles(sliced_collision_checker, rectangle_split_a, output);
    create_collision_free_rectangles(sliced_collision_checker, rectangle_split_b, output);
}

std::vector<::collision::RectangleAABBPtr>
CollisionFilterBase::create_collision_free_rectangles(const ::collision::CollisionChecker &sliced_collision_checker,
                                                      const ::collision::RectangleAABBPtr &rectangle) {
    std::vector<::collision::RectangleAABBPtr> output{};
    create_collision_free_rectangles(sliced_collision_checker, rectangle, output);
    return output;
}

std::vector<reach_flow::sets::BaseSet> CollisionFilterBase::filterCollidingStates(int step,
                                                                                  reach_flow::sets::BaseSet &set) {
    ::collision::RectangleAABBPtr aabb = conversion::rect_to_aabb(set.position_rectangle());

    // make a window query w.r.t rectangles to speed up the collision check
    const auto sliced_collision_checker = collision_checker->timeSlice(step)->windowQuery(*aabb);

    const auto vec_aabbs_split = create_collision_free_rectangles(*sliced_collision_checker, aabb);

    // convert collision-free rectangles back to base sets
    // rough estimate for nodes processed by each thread
    const auto reserve_size = vec_aabbs_split.size() / static_cast<size_t>(num_threads);
    std::vector<std::vector<sets::BaseSet>> thread_local_results(num_threads);

#pragma omp parallel num_threads(num_threads) default(none)                                                            \
    shared(vec_aabbs_split, set, thread_local_results, reserve_size)
    {
        auto &local_rectangles_split = thread_local_results[omp_get_thread_num()];
        local_rectangles_split.reserve(reserve_size);

#pragma omp for nowait
        for (const auto &aabb_split : vec_aabbs_split) {
            auto [lon_min, lat_min, lon_max, lat_max] = conversion::aabb_to_rect(*aabb_split);
            auto set_copy = set;
            set_copy.clamp_p_lon_min(lon_min);
            set_copy.clamp_p_lon_max(lon_max);
            set_copy.clamp_p_lat_min(lat_min);
            set_copy.clamp_p_lat_max(lat_max);
            local_rectangles_split.emplace_back(std::move(set_copy));
        }
    }

    // Merge thread-local results into the shared vector in a deterministic order
    std::vector<sets::BaseSet> rectangles_split;
    for (const auto &local_result : thread_local_results) {
        std::ranges::move(local_result, std::back_inserter(rectangles_split));
    }

    return rectangles_split;
}
