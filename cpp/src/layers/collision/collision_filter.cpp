#include "cr_reach_flow/layers/collision/collision_filter.hpp"

#include <cmath>

using namespace reach_flow::layers::collision;

std::unique_ptr<::collision::RectangleAABB> CollisionFilterBase::aabb_from_bounds(double lon_min, double lat_min,
                                                                                  double lon_max, double lat_max) {
    auto length = lon_max - lon_min;
    auto width = lat_max - lat_min;
    auto center_lon = (lon_max + lon_min) / 2;
    auto center_lat = (lat_max + lat_min) / 2;

    return std::make_unique<::collision::RectangleAABB>(length / 2, width / 2, Eigen::Vector2d(center_lon, center_lat));
}

std::tuple<double, double, double, double>
CollisionFilterBase::get_aabb_bounds(const ::collision::RectangleAABB &aabb) {
    auto lon_min = aabb.center_x() - aabb.r_x();
    auto lon_max = aabb.center_x() + aabb.r_x();
    auto lat_min = aabb.center_y() - aabb.r_y();
    auto lat_max = aabb.center_y() + aabb.r_y();

    return {lon_min, lat_min, lon_max, lat_max};
}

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

std::vector<::collision::RectangleAABBPtr>
CollisionFilterBase::create_collision_free_rectangles(const ::collision::CollisionChecker &sliced_collision_checker,
                                                      const ::collision::RectangleAABBPtr &rectangle) {
    if (!sliced_collision_checker.collide(rectangle)) {
        // case 1: rectangle does not collide, return itself
        return {rectangle};
    } else if (diagonal_squared(*rectangle) < terminal_radius_squared) {
        // case 2: the diagonal is smaller than the terminal radius, return nothing
        return {};
    } else {
        // case 3: colliding but diagonal is long enough. split into two halves.
        auto [rectangle_split_a, rectangle_split_b] = split_rectangle_into_two(rectangle);

        auto vec_rectangles_split_a = create_collision_free_rectangles(sliced_collision_checker, rectangle_split_a);
        auto vec_rectangles_split_b = create_collision_free_rectangles(sliced_collision_checker, rectangle_split_b);

        vec_rectangles_split_a.reserve(vec_rectangles_split_a.size() + vec_rectangles_split_b.size());
        vec_rectangles_split_a.insert(vec_rectangles_split_a.end(),
                                      std::make_move_iterator(vec_rectangles_split_b.begin()),
                                      std::make_move_iterator(vec_rectangles_split_b.end()));

        return vec_rectangles_split_a;
    }
}

std::vector<reach_flow::sets::BaseSet> CollisionFilterBase::filterCollidingStates(int step,
                                                                                  reach_flow::sets::BaseSet &set) {
    auto [p_lon_min, p_lat_min, p_lon_max, p_lat_max] = set.position_rectangle();

    ::collision::RectangleAABBPtr aabb = aabb_from_bounds(p_lon_min, p_lat_min, p_lon_max, p_lat_max);

    // make a window query w.r.t rectangles to speed up the collision check
    auto sliced_collision_checker = collision_checker.timeSlice(step)->windowQuery(*aabb);

    auto vec_aabbs_split = create_collision_free_rectangles(*sliced_collision_checker, aabb);

    // convert collision-free rectangles back to ReachPolygons
    auto rectangles_split = vec_aabbs_split | std::views::transform([&set](auto &aabb) {
                                auto [lon_min, lat_min, lon_max, lat_max] = get_aabb_bounds(*aabb);
                                auto set_copy = set;
                                set.clamp_p_lon_min(lon_min);
                                set.clamp_p_lon_max(lon_max);
                                set.clamp_p_lat_min(lat_min);
                                set.clamp_p_lat_max(lat_max);
                                return set_copy;
                            });

    return {rectangles_split.begin(), rectangles_split.end()};
}
