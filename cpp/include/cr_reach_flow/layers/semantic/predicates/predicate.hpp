#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <unordered_set>

namespace reach_flow::layers::semantic::predicates {
class Predicate {
  private:
    bool negated;

  protected:
    [[nodiscard]] virtual std::vector<reach_flow::sets::BaseSet>
    _restrict_reach_node_mandatory(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                                   const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const = 0;

    [[nodiscard]] virtual std::vector<reach_flow::sets::BaseSet>
    _restrict_reach_node_forbidden(int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                                   const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const = 0;

  public:
    Predicate(bool negated);

    virtual ~Predicate() = default;

    [[nodiscard]] std::vector<reach_flow::sets::BaseSet>
    restrict_reach_node(int set, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
                        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs);
};
} // namespace reach_flow::layers::semantic::predicates
