#pragma once

#include "cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp"

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the obstacle vehicle is in the intersection with the ego vehicle
 */
class InIntersectionConflictAreaOfEgoPredicate : public RegionIndependentPredicate {
  private:
    size_t obstacle_id;
    std::unordered_set<size_t> route_lanelet_ids;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_positive(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_negative(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    /**
     * Creates vector of all the lanelets with type intersection on the route of the ego vehicle

     * @param world World
     * @param ego_ccs curvilinear coordinate system
     * @return The vector of lanelets
     */
    [[nodiscard]] std::vector<std::shared_ptr<Lanelet>> get_ego_lanelets_from_route_type_intersection(
        const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

    [[nodiscard]] bg::model::linestring<point_type> eigenToLineString(const geometry::EigenPolyline &poly) const;

  public:
    /**
     * Constructor for in intersection conflict area of ego predicate.
     *
     * @param negated Whether the predicate is negated
     * @param obstacle_id ID of the obstacle vehicle that is in the intersection area of ego vehicle
     * @param route_lanelet_ids Lanelet IDs along the route of ego vehicle
     */
    InIntersectionConflictAreaOfEgoPredicate(bool negated, size_t obstacle_id,
                                             std::unordered_set<size_t> route_lanelet_ids);
};
} // namespace reach_flow::model_checking::predicates::position
