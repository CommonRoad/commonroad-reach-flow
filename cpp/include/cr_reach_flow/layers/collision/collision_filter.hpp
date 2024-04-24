#pragma once

#include "cr_reach_flow/layers/collision/collision_checkable.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <ranges>
#include <vector>

namespace reach_flow::layers::collision {

class CollisionFilterBase {
  private:
    double terminal_radius_squared;
    ::collision::CollisionChecker collision_checker;

    /**
     * Create an axis-aligned bounding box (AABB) from the given bounds.
     *
     * @param lon_min The minimum longitudinal position.
     * @param lat_min The minimum lateral position.
     * @param lon_max The maximum longitudinal position.
     * @param lat_max The maximum lateral position.
     * @return The AABB.
     */
    [[nodiscard]] static std::unique_ptr<::collision::RectangleAABB> aabb_from_bounds(double lon_min, double lat_min,
                                                                                      double lon_max, double lat_max);

    /**
     * Get the bounds of the given axis-aligned bounding box (AABB).
     *
     * @param aabb The AABB.
     * @return Tuple of the minimum longitudinal, minimum lateral, maximum longitudinal, and maximum lateral positions.
     */
    [[nodiscard]] static std::tuple<double, double, double, double>
    get_aabb_bounds(const ::collision::RectangleAABB &aabb);

    /**
     * Compute the squared diagonal of the given rectangle.
     *
     * @param rectangle The rectangle.
     * @return The squared length of the rectangle diagonal.
     */
    [[nodiscard]] static double diagonal_squared(const ::collision::RectangleAABB &rectangle);

    /**
     * Split the given rectangle in half along its longer axis.
     *
     * @param rectangle The rectangle.
     * @return The two halves of the rectangle.
     */
    [[nodiscard]] static std::tuple<::collision::RectangleAABBPtr, ::collision::RectangleAABBPtr>
    split_rectangle_into_two(::collision::RectangleAABBPtr const &rectangle);

    /**
     * Remove colliding states from the given rectangle.
     *
     * If a collision happens between a rectangle and other object, and that the diagonal of the rectangle is greater
     * than the terminal radius, it is split into two new rectangles in whichever edge (lon/lat) that is longer.
     *
     * @param sliced_collision_checker Time-sliced collision checker to determine if a collision happens.
     * @param rectangle The rectangle.
     * @return Rectangles without colliding states.
     */
    [[nodiscard]] std::vector<::collision::RectangleAABBPtr>
    create_collision_free_rectangles(const ::collision::CollisionChecker &sliced_collision_checker,
                                     const ::collision::RectangleAABBPtr &rectangle);

  protected:
    /**
     * Remove colliding states from the given base set.
     *
     * @param step The time step to consider for collision checking.
     * @param set The base set.
     * @return Base sets without colliding states.
     */
    std::vector<reach_flow::sets::BaseSet> filterCollidingStates(int step, reach_flow::sets::BaseSet &set);
};

template <CollisionCheckable T> class CollisionFilter : public Layer<T>, private CollisionFilterBase {
    std::vector<T> process(T &node) override;
};

template <CollisionCheckable T> std::vector<T> CollisionFilter<T>::process(T &node) {
    auto &set = node.get_set();
    // TODO: Get time step from outside
    std::vector<reach_flow::sets::BaseSet> collision_free_sets = filterCollidingStates(0, set);
    auto new_nodes =
        collision_free_sets | std::views::transform([&node](auto &set) { return node.copy_with_set(std::move(set)); });
    return std::vector<T>{new_nodes.begin(), new_nodes.end()};
}

} // namespace reach_flow::layers::collision
