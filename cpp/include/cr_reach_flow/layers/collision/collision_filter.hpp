#pragma once

#include "cr_reach_flow/layers/collision/collision_checkable.hpp"
#include "cr_reach_flow/layers/layer.hpp"

#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <ranges>
#include <vector>

namespace reach_flow::layers::collision {

class CollisionFilterBase {
  private:
    double terminal_radius_squared{};
    ::collision::CollisionChecker collision_checker;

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
    std::vector<T> process(int time_step, T &node) override;
};

template <CollisionCheckable T> std::vector<T> CollisionFilter<T>::process(int time_step, T &node) {
    auto &set = node.get_set();
    std::vector<reach_flow::sets::BaseSet> collision_free_sets = filterCollidingStates(time_step, set);
    auto new_nodes =
        collision_free_sets | std::views::transform([&node](auto &set) { return node.copy_with_set(std::move(set)); });
    return std::vector<T>{new_nodes.begin(), new_nodes.end()};
}

} // namespace reach_flow::layers::collision
