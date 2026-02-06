#pragma once

#include "cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp"

namespace reach_flow::model_checking::predicates::priority {
/**
 * Predicate that is true if and only if the ego vehicle has priority
 */
class EgoHasPriorityPredicate : public RegionDependentPredicate {
  private:
    size_t obstacle_id;
    Direction ego_dir;
    Direction obstacle_dir;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_positive(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                               const std::shared_ptr<layers::semantic::regions::Region> &region) const override;

    [[nodiscard]] std::vector<sets::BaseSet>
    restrict_base_set_negative(int step, sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                               const std::shared_ptr<layers::semantic::regions::Region> &region) const override;

    /**
     * Creates vector of lanelets with type incoming the ego vehicle occupies
     *
     * @param region Region
     * @return Vector of lanelets
     */
    [[nodiscard]] std::vector<std::shared_ptr<Lanelet>>
    get_ego_incoming_lanelets(const std::shared_ptr<layers::semantic::regions::Region> &region) const;

  public:
    /**
     * Constructor for has priority predicate.
     *
     * @param negated Whether the predicate is negated.
     * @param obstacle_id ID of the other vehicle that ego vehicle has priority over
     * @param ego_dir Direction to where ego vehicle turns
     * @param obstacle_dir Direction to where obstacle vehicle turns
     */
    EgoHasPriorityPredicate(bool negated, size_t obstacle_id, Direction ego_dir, Direction obstacle_dir);
};
} // namespace reach_flow::model_checking::predicates::priority
