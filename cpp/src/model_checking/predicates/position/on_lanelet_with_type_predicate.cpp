#include "cr_reach_flow/model_checking/predicates/position/on_lanelet_with_type_predicate.hpp"

#include <ranges>

using namespace reach_flow::model_checking::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

OnLaneletWithTypePredicate::OnLaneletWithTypePredicate(bool negated, LaneletType lanelet_type)
    : RegionDependentPredicate(negated), lanelet_type(lanelet_type) {}

std::vector<BaseSet> OnLaneletWithTypePredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (region_includes_type(region)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::vector<BaseSet> OnLaneletWithTypePredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (!region_includes_type(region)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

bool OnLaneletWithTypePredicate::region_includes_type(
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    return std::ranges::any_of(region->get_lanelets(),
                               [this](const auto &lanelet) { return lanelet.second->hasLaneletType(lanelet_type); });
}
