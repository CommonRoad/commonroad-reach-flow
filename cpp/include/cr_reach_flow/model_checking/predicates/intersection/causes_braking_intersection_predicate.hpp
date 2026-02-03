#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"
#include "cr_reach_flow/sets/rectangle_splitter.hpp"

namespace reach_flow::model_checking::predicates::intersection {

/**
 * Predicate that is true if and only if from the obstacle's point of view,
 * the ego vehicle's front is behind the obstacle's rear.
 */
class CausesBrakingIntersectionPredicate : public RegionIndependentPredicate {
  private:
    size_t obstacle_id;
    double ego_length;
    double distance_threshold;
    double acceleration_threshold;
    double line_sample_distance;

    static std::optional<double> get_obstacle_acceleration(int step, const std::shared_ptr<Obstacle> &obstacle);

    [[nodiscard]] std::optional<Eigen::Vector2d>
    get_obstacle_front_global_position(int step, const std::shared_ptr<Obstacle> &obstacle) const;

    // returns the front longitude of obstacle in its own ccs
    [[nodiscard]] std::optional<double> get_obstacle_front(int step, const std::shared_ptr<World> &world,
                                                           const std::shared_ptr<Obstacle> &obstacle) const;

    static std::shared_ptr<geometry::CurvilinearCoordinateSystem>
    get_obstacle_ccs(int step, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacle);

    [[nodiscard]] sets::Line get_separating_line_according_to_obstacle_front(
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &obstacle_ccs, double obstacle_front) const;

    [[nodiscard]] std::vector<sets::Rectangle> split_rectangle_with_line_and_get_regions_on_one_side(
        const sets::Rectangle &rectangle, const sets::Line &separating_line,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, bool take_negative_side) const;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_positive(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_negative(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    /**
     * Constructor for behind obstacle predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @param ego_length Length of the ego vehicle.
     */
    CausesBrakingIntersectionPredicate(bool negated, size_t obstacle_id, double ego_length, double distance_threshold,
                                       double acceleration_threshold, double line_sample_distance,
                                       bool approx_line_in_cartesian_coords);
};
} // namespace reach_flow::model_checking::predicates::intersection
