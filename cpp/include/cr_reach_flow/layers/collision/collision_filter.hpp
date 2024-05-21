#pragma once

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"
#include "cr_reach_flow/layers/collision/collision_checkable.hpp"
#include "cr_reach_flow/layers/layer.hpp"

#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <ranges>
#include <vector>

namespace reach_flow::layers::collision {

class CollisionFilterBase {
  private:
    double terminal_radius_squared{default_terminal_radius * default_terminal_radius};
    ::collision::CollisionCheckerPtr collision_checker;

    /**
     * Stop creating new OpenMP tasks when the diagonal is smaller than this factor times the terminal radius.
     */
    double stop_omp_task_threshold_factor{8};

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

  public:
    static constexpr double default_terminal_radius{0.7};

    /**
     * Create a collision filter layer with an empty collision checker.
     *
     * @param terminal_radius Stop splitting rectangles when the diagonal is smaller than this value.
     */
    explicit CollisionFilterBase(double terminal_radius);

    /**
     * Create a collision filter layer with the given collision checker.
     *
     * @param collision_checker The collision checker.
     * @param terminal_radius Stop splitting rectangles when the diagonal is smaller than this value.
     */
    explicit CollisionFilterBase(::collision::CollisionCheckerPtr collision_checker, double terminal_radius);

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
  private:
    int num_threads{4};

  public:
    /**
     * Create a collision filter layer with an empty collision checker.
     *
     * @param terminal_radius Stop splitting rectangles when the diagonal is smaller than this value.
     */
    explicit CollisionFilter(double terminal_radius = default_terminal_radius);

    /**
     * Create a collision filter layer with the given collision checker.
     *
     * @param collision_checker The collision checker.
     * @param terminal_radius Stop splitting rectangles when the diagonal is smaller than this value.
     */
    explicit CollisionFilter(::collision::CollisionCheckerPtr collision_checker,
                             double terminal_radius = default_terminal_radius);

    /**
     * Remove colliding states from the given node.
     *
     * @param time_step The time step to consider for collision checking.
     * @param node The node to filter.
     * @param initialize Irrelevant for this layer.
     * @return Vector of filtered nodes.
     */
    std::vector<T> process(int time_step, T &node, [[maybe_unused]] bool initialize = false) override;

    /**
     * Remove colliding states from the given nodes.
     *
     * @param time_step The time step to consider for collision checking.
     * @param nodes The vector of nodes to filter.
     * @param initialize Irrelevant for this layer.
     * @return Vector of filtered nodes.
     */
    std::vector<T> process_all(int time_step, std::vector<T> &nodes, [[maybe_unused]] bool initialize = false) override;
};

template <CollisionCheckable T> CollisionFilter<T>::CollisionFilter(double terminal_radius)
    : CollisionFilterBase(terminal_radius) {}

template <CollisionCheckable T>
CollisionFilter<T>::CollisionFilter(::collision::CollisionCheckerPtr collision_checker, double terminal_radius)
    : CollisionFilterBase(collision_checker, terminal_radius) {}

template <CollisionCheckable T>
std::vector<T> CollisionFilter<T>::process(int time_step, T &node, [[maybe_unused]] bool initialize) {
    std::vector<T> new_nodes;
#pragma omp parallel num_threads(num_threads)
#pragma omp single
    {
        auto &set = node.get_set();
        std::vector<reach_flow::sets::BaseSet> collision_free_sets = filterCollidingStates(time_step, set);
        auto new_nodes_ = collision_free_sets |
                          std::views::transform([&node](auto &set) { return node.copy_with_set(std::move(set)); });
        new_nodes = {new_nodes_.begin(), new_nodes_.end()};
    }
    return std::vector<T>{new_nodes.begin(), new_nodes.end()};
}

template <CollisionCheckable T>
std::vector<T> CollisionFilter<T>::process_all(int time_step, std::vector<T> &nodes, [[maybe_unused]] bool initialize) {
    std::vector<T> new_nodes;
#pragma omp parallel num_threads(num_threads)
#pragma omp single
    { new_nodes = this->Layer<T>::process_all(time_step, nodes, initialize); }
    return new_nodes;
}

} // namespace reach_flow::layers::collision
