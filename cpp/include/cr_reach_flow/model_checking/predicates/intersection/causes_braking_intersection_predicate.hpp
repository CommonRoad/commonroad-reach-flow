#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"
#include "cr_reach_flow/sets/rectangle_splitter.hpp"

namespace reach_flow::model_checking::predicates::intersection {

/**
 * Predicate that is true if and only if:
 * 1) The obstacle's deceleration exceeds the specified acceleration_threshold, and
 * 2) The longitudinal distance from the obstacle's front to the ego vehicle's rear
 *    is less than distance_threshold (i.e., the ego vehicle is directly ahead
 *    within the specified gap).
 */
class CausesBrakingIntersectionPredicate : public RegionIndependentPredicate {
  private:
    size_t obstacle_id;
    double ego_length;
    double ego_width;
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

    /**
     * @brief Compute arc length from chord length for a circle.
     * @param r Circle radius.
     * @param chord_length Chord length.
     * @return Corresponding arc length.
     */
    static double get_arc_length_from_chord_length(double r, double chord_length);

    /**
     * Splits @param base_set with a separating line in the Cartesian frame.
     * The separating line goes through the coordinate (s_cutoff, 0) in @param obstacle_ccs
     * and is orthogonal to the reference path of @param obstacle_ccs
     * and the cutoff longitude s_cutoff is computed as:
     * @param obstacle_front_local + @ref distance_threshold + @param offset_between_ego_front_and_center
     * Note that @param offset_between_ego_front_and_center refers to
     * the longitudinal offset between ego's front and center in @param obstacle_ccs
     */
    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_by_obstacle_front(sets::BaseSet base_set,
                                        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                                        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &obstacle_ccs,
                                        double obstacle_front_local, const Eigen::Vector2d &obstacle_front_global,
                                        double offset_between_ego_front_and_center, bool should_take_near_side) const;

    [[nodiscard]] sets::Line get_separating_line_according_to_obstacle_front(
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &obstacle_ccs, double obstacle_front,
        double offset_between_ego_front_and_center) const;

    [[nodiscard]] std::vector<sets::Rectangle> split_rectangle_with_line_and_get_regions_on_one_side(
        const sets::Rectangle &rectangle, const sets::Line &separating_line,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, bool should_take_negative_side) const;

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
     * @param ego_width Width of the ego vehicle.
     * @param distance_threshold Distance threshold between the ego vehicle and the obstacle. If the distance exceeds
     * this threshold, the ego vehicle is not considered to have caused the obstacle vehicle to brake.
     * @param acceleration_threshold Acceleration threshold for the obstacle vehicle. If the obstacle is not
     * braking harder than this threshold (i.e., its acceleration is greater than this value), its braking is ignored.
     * @param line_sample_distance Sampling distance, used when converting segments from the Cartesian frame to ego_ccs.
     */
    CausesBrakingIntersectionPredicate(bool negated, size_t obstacle_id, double ego_length, double ego_width,
                                       double distance_threshold, double acceleration_threshold,
                                       double line_sample_distance);
};
} // namespace reach_flow::model_checking::predicates::intersection
