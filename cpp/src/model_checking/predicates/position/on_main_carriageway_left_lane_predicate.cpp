#include "cr_reach_flow/model_checking/predicates/position/on_main_carriageway_left_lane_predicate.hpp"

#include <ranges>

using namespace reach_flow::model_checking::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

OnMainCarriagewayLeftLanePredicate::OnMainCarriagewayLeftLanePredicate(bool negated)
    : RegionDependentPredicate(negated) {}

std::vector<BaseSet> OnMainCarriagewayLeftLanePredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (region_on_mcw_left_lane(region)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::vector<BaseSet> OnMainCarriagewayLeftLanePredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (!region_on_mcw_left_lane(region)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

bool OnMainCarriagewayLeftLanePredicate::region_on_mcw_left_lane(
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) {
    return std::ranges::any_of(region->get_lanelets(), [](const auto &pair) {
        const auto &lanelet = pair.second;
        return (lanelet->getAdjacentLeft().adj == nullptr ||
                ((lanelet->getAdjacentLeft().adj != nullptr) && (!lanelet->getAdjacentLeft().oppositeDir) &&
                 !lanelet->getAdjacentLeft().adj->hasLaneletType(LaneletType::mainCarriageWay))) &&
               lanelet->hasLaneletType(LaneletType::mainCarriageWay);
    });
}
