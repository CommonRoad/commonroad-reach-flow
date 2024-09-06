#pragma once

#include "cr_reach_flow/model_checking/predicates/predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include "commonroad_cpp/world.h"
#include "geometry/curvilinear_coordinate_system.h"

#include <unordered_set>

namespace reach_flow::model_checking::predicates {
class LaneletDependentPredicate : public Predicate {
  protected:
    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> restrict_base_set_positive(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
        const std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &region) const final;
    /**
     * Restrict the given base set according to the predicate.
     *
     * @param step The current time step.
     * @param base_set The base set to restrict.
     * @param world A world object representing the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param region Region associated with base_set.
     * @return Vector of base sets that are subsets of the given base set and satisfy the predicate.
     */
    [[nodiscard]] virtual std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_positive(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                               const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const = 0;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> restrict_base_set_negative(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
        const std::optional<std::shared_ptr<reach_flow::layers::semantic::regions::Region>> &region) const final;
    /**
     * Restrict the given base set according to the negated predicate.
     *
     * @param step The current time step.
     * @param base_set The base set to restrict.
     * @param world A world object representing the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param region Region associated with base_set.
     * @return Vector of base sets that are subsets of the given base set and satisfy the negated predicate.
     */
    [[nodiscard]] virtual std::vector<reach_flow::sets::BaseSet>
    restrict_base_set_negative(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                               const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const = 0;

  public:
    /**
     * Create a predicate.
     *
     * @param negated If true, the predicate is negated.
     */
    explicit LaneletDependentPredicate(bool negated);

    /**
     * Restrict the given base set according to the potentially negated predicate.
     *
     * @param step The current time step.
     * @param base_set The base set to restrict.
     * @param world A world object representing the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param region Region associated with base_set.
     * @return Vector of non-empty base sets that are subsets of the given base set and satisfy the potentially negated
     * predicate.
     */
    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_base_set(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                      const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                      const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region);
};
} // namespace reach_flow::model_checking::predicates
