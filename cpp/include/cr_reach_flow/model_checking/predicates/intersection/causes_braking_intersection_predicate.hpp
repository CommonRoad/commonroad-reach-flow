#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::intersection {

/**
 * Predicate that is true if and only if the ego vehicle's front is behind the obstacle's rear.
 */
class CausesBrakingIntersectionPredicate : public RegionIndependentPredicate {
  private:
    size_t obstacle_id;
    double ego_length;
    double distance_threshold;
    double acceleration_threshold;

    [[nodiscard]] std::optional<double> get_obstacle_acceleration(int step,
                                                                  const std::shared_ptr<Obstacle> &obstacle) const;
    std::optional<double> get_obstacle_front(int step, const std::shared_ptr<World> &world,
                                             const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                                             const std::shared_ptr<Obstacle> &obstacle) const;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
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
                                       double acceleration_threshold);
};
} // namespace reach_flow::model_checking::predicates::intersection
