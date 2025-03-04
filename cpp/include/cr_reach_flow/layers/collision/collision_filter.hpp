#pragma once

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/nodes/concepts/collision_checkable.hpp"

#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <ranges>
#include <vector>

namespace reach_flow::layers::collision {

class CollisionFilterBase {
  private:
    double terminal_radius_squared{default_terminal_radius * default_terminal_radius};
    ::collision::CollisionCheckerPtr collision_checker;

    double stop_omp_task_threshold_factor{default_stop_omp_task_threshold_factor};
    int num_threads{default_num_threads};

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
     * Remove colliding states from the given rectangle. This method should be called from within an OpenMP task.
     *
     * If a collision happens between a rectangle and other object, and that the diagonal of the rectangle is greater
     * than the terminal radius, it is split into two new rectangles in whichever edge (lon/lat) that is longer.
     *
     * @param sliced_collision_checker Time-sliced collision checker to determine if a collision happens.
     * @param rectangle The rectangle.
     * @param output The output vector to store the collision-free rectangles.
     */
    void create_collision_free_rectangles(const ::collision::CollisionChecker &sliced_collision_checker,
                                          const ::collision::RectangleAABBPtr &rectangle,
                                          std::vector<::collision::RectangleAABBPtr> &output);
    /**
     * Remove colliding states from the given rectangle.
     *
     * Internally, this calls the OpenMP parallelized overload of this method.
     *
     * @param sliced_collision_checker Time-sliced collision checker to determine if a collision happens.
     * @param rectangle The rectangle.
     * @return A vector of collision-free rectangles.
     */
    std::vector<::collision::RectangleAABBPtr>
    create_collision_free_rectangles(const ::collision::CollisionChecker &sliced_collision_checker,
                                     const ::collision::RectangleAABBPtr &rectangle);

  public:
    static constexpr double default_terminal_radius{0.7};

    static constexpr double default_stop_omp_task_threshold_factor{4};
    static constexpr int default_num_threads{4};

    /**
     * Create a collision filter layer with the given collision checker.
     *
     * @param collision_checker The collision checker.
     * @param terminal_radius Stop splitting rectangles when the diagonal is smaller than this value.
     * @param num_threads The number of OpenMP threads to use.
     * @param stop_omp_task_threshold_factor Stop creating new OpenMP tasks when the diagonal is smaller than this
     * factor times the terminal radius.
     */
    explicit CollisionFilterBase(::collision::CollisionCheckerPtr collision_checker,
                                 double terminal_radius = default_terminal_radius,
                                 int num_threads = default_num_threads,
                                 double stop_omp_task_threshold_factor = default_stop_omp_task_threshold_factor);

    /**
     * Remove colliding states from the given base set.
     *
     * @param step The time step to consider for collision checking.
     * @param set The base set.
     * @return Base sets without colliding states.
     */
    std::vector<sets::BaseSet> filterCollidingStates(int step, sets::BaseSet &set);
};

template <nodes::concepts::CollisionCheckable T> class CollisionFilter : public Layer<T>, private CollisionFilterBase {
  public:
    /**
     * Create a collision filter layer with the given collision checker.
     *
     * @param collision_checker The collision checker.
     * @param terminal_radius Stop splitting rectangles when the diagonal is smaller than this value.
     * @param num_threads The number of OpenMP threads to use.
     * @param stop_omp_task_threshold_factor Stop creating new OpenMP tasks when the diagonal is smaller than this
     * factor times the terminal radius.
     */
    explicit CollisionFilter(::collision::CollisionCheckerPtr collision_checker,
                             double terminal_radius = default_terminal_radius, int num_threads = default_num_threads,
                             double stop_omp_task_threshold_factor = default_stop_omp_task_threshold_factor);

    /**
     * Remove colliding states from the given node.
     *
     * @param time_step The time step to consider for collision checking.
     * @param node The node to filter.
     * @param initialize Irrelevant for this layer.
     * @return Vector of filtered nodes.
     */
    std::vector<T> process(int time_step, T &node, [[maybe_unused]] bool initialize = false) override;
};

template <nodes::concepts::CollisionCheckable T>
CollisionFilter<T>::CollisionFilter(::collision::CollisionCheckerPtr collision_checker, double terminal_radius,
                                    int num_threads, double stop_omp_task_threshold_factor)
    : CollisionFilterBase(collision_checker, terminal_radius, num_threads, stop_omp_task_threshold_factor) {}

template <nodes::concepts::CollisionCheckable T>
std::vector<T> CollisionFilter<T>::process(int time_step, T &node, [[maybe_unused]] bool initialize) {
    auto &set = node.get_set();
    std::vector<sets::BaseSet> collision_free_sets = filterCollidingStates(time_step, set);
    auto new_nodes =
        collision_free_sets | std::views::transform([&node](auto &set) { return node.copy_with_set(std::move(set)); });
    return {new_nodes.begin(), new_nodes.end()};
}

} // namespace reach_flow::layers::collision
