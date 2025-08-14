#pragma once

#include "cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp"

#include <collision/solvers/boost/boost_object_polygon.h>

namespace reach_flow::model_checking::predicates::position {

/**
 * Predicate that is true if and only if the ego vehicle is in the lane of the other vehicle
 */
class InIntersectionConflictAreaPredicate : public RegionDependentPredicate {
  private:
    size_t obstacle_id;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> restrict_base_set_positive(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
        const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> restrict_base_set_negative(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
        const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const override;

    /**
     * Creates multi_polygon of intersecting areas of obstacle and ego lanelets that are of type intersection

     * @param obstacle_id ID of the other vehicle that ego vehicle is in the intersection of
     * @param world World
     * @param step Timestep
     * @param region Region
     * @return The multi_polygon
     */
    [[nodiscard]] multi_polygon_type get_conflict_area_of_intersection_lanelets(
        size_t obstacle_id, const std::shared_ptr<World> &world, int step,
        const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const;

    /**
     * Creates vector of lanelets with type intersection the obstacle vehicle occupies

     * @param obstacle_id ID of the other vehicle that ego vehicle is in the intersection of
     * @param world World
     * @param step Timestep
     * @return The vector of lanelets
     */
    [[nodiscard]] std::vector<std::shared_ptr<Lanelet>>
    get_obstacle_lanelets_type_intersection(size_t obstacle_id, const std::shared_ptr<World> &world, int step) const;

    /**
     * Creates vector of lanelets with type intersection the ego vehicle occupies

     * @param region Region
     * @return The vector of lanelets
     */
    [[nodiscard]] std::vector<std::shared_ptr<Lanelet>> get_ego_lanelets_type_intersection(
        const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const;

    /**
     * Creates vector of lanelets that are only of type intersection given a vector of lanelets

     * @param lanelet_vector Vector of lanelets where only lanelets of type intersection get returned
     * @return The vector of lanelets
     */
    [[nodiscard]] std::vector<std::shared_ptr<Lanelet>>
    get_intersection_lanelets(const std::vector<std::shared_ptr<Lanelet>> &lanelet_vector) const;

    /**
     * Creates a multi_polygon of all the intersections of the lanelets
     *
     * @param ego_lanelets Vector of lanelets the ego vehicle occupies
     * @param obst_lanelets Vector of lanelet the obstacle vehicle occupies
     * @return The multi_polygon
     */
    [[nodiscard]] multi_polygon_type
    get_conflict_area_lanelets_as_polygon(const std::vector<std::shared_ptr<Lanelet>> &ego_lanelets,
                                          const std::vector<std::shared_ptr<Lanelet>> &obst_lanelets) const;

    /**
     * Converts a rectangle into a poylgon
     *
     * @param rect Rectangle that gets converted into a polygon
     * @return The polygon
     */
    [[nodiscard]] polygon_type convert_rectangle_to_polygon(const sets::Rectangle &rect) const;

    /**
     * Creates a multi_polygon that is the intersection of the lanetes' conflict area with the base sets
     *
     * @param conflict_area_multi Conflict area of lanelets
     * @param base_set Base Set
     * @param ego_ccs CCS of ego vehicle
     * @return The multi_polygon
     */
    [[nodiscard]] multi_polygon_type
    intersect_conflict_area_with_base_set(const multi_polygon_type conflict_area_multi, const sets::BaseSet &base_set,
                                          const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

  public:
    /**
     * Constructor for in intersection conflict area predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the other vehicle that ego vehicle is in the intersection of
     */
    InIntersectionConflictAreaPredicate(bool negated, size_t obstacle_id);
};
} // namespace reach_flow::model_checking::predicates::position
