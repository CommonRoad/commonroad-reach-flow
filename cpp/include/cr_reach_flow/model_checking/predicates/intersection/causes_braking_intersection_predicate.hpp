#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::intersection {

/**
 * Predicate that is true if and only if from the obstacle's point of view,
 * the ego vehicle's front is behind the obstacle's rear.
 */
class CausesBrakingIntersectionPredicate : public RegionIndependentPredicate {
  private:
    const double LINE_SAMPLE_DISTANCE = 0.1;
    static constexpr bool APPROX_LINE_IN_CARTESIAN_COORDS = true; // TODO: put this in where appropriate

    size_t obstacle_id;
    double ego_length;
    double distance_threshold;
    double acceleration_threshold;

    [[nodiscard]] std::optional<double> get_obstacle_acceleration(int step,
                                                                  const std::shared_ptr<Obstacle> &obstacle) const;

    [[nodiscard]] std::optional<std::pair<double, double>>
    get_obstacle_front_global_position(int step, const std::shared_ptr<Obstacle> &obstacle) const;

    [[nodiscard]] double get_obstacle_front(int step, const std::shared_ptr<World> &world,
                                            const std::shared_ptr<Obstacle> &obstacle) const;

    [[nodiscard]] std::optional<double>
    get_obstacle_global_orientation(int step, const std::shared_ptr<Obstacle> &obstacle) const;

    [[nodiscard]] std::optional<double> get_obstacle_orientation(int step, const std::shared_ptr<World> &world,
                                                                 const std::shared_ptr<Obstacle> &obstacle) const;

    [[nodiscard]] std::optional<Eigen::Vector2d> get_obstacle_position_in_curvilinear_coordinate(
        int step, const std::shared_ptr<Obstacle> &obstacle,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

    [[nodiscard]] std::shared_ptr<geometry::CurvilinearCoordinateSystem>
    get_obstacle_ccs(int step, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacle) const;

    // Returns the point (x', y') obtained by moving a distance `distance` from (x, y)
    // along the given orientation (in [rad]).
    [[nodiscard]] std::pair<double, double> get_position_with_offset(double x, double y, double distance,
                                                                     double orientation) const;

    // returns a line that is orthogonal to the orientation (in [rad]) and passes through point (x, y)
    [[nodiscard]] reach_flow::sets::Line get_line_from_orientation_and_position(double orientation, double x,
                                                                                double y) const;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] bool is_point_on_right_side_of_segment(const sets::BoostSegment &segment,
                                                         const Eigen::Vector2d &p) const;

  public:
    /**
     * Constructor for behind obstacle predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the obstacle.
     * @param ego_length Length of the ego vehicle.
     */
    CausesBrakingIntersectionPredicate(bool negated, size_t obstacle_id, double ego_length, double distance_threshold,
                                       double acceleration_threshold);
};
} // namespace reach_flow::model_checking::predicates::intersection
