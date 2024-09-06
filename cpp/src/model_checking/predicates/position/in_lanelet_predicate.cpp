#include "cr_reach_flow/model_checking/predicates/position/in_lanelet_predicate.hpp"

using namespace reach_flow::model_checking::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

InLaneletPredicate::InLaneletPredicate(bool negated, size_t lanelet_id)
    : LaneletDependentPredicate(negated), lanelet_id(lanelet_id) {}

std::vector<BaseSet> InLaneletPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (region->get_lanelets().contains(lanelet_id)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::vector<BaseSet> InLaneletPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (!region->get_lanelets().contains(lanelet_id)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}
