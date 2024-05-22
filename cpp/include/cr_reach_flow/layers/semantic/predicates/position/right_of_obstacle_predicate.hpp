#pragma once

#include "cr_reach_flow/layers/semantic/predicates/predicate.hpp"

namespace reach_flow::layers::semantic::predicates::position {

class RightOfObstaclePredicate : public Predicate {
  private:
    size_t obstacle_id;
    double ego_width;

    [[nodiscard]] std::optional<double>
    _get_obstacle_right(int step, const std::shared_ptr<World> &world,
                        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> _restrict_reach_node_mandatory(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet> _restrict_reach_node_forbidden(
        int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const override;

  public:
    RightOfObstaclePredicate(bool negated, size_t obstacle_id, double ego_width);
};
} // namespace reach_flow::layers::semantic::predicates::position
