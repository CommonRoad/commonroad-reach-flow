#include "cr_reach_flow/model_checking/predicates/position/on_main_carriageway_right_lane_predicate.hpp"

#include <ranges>

using namespace reach_flow::model_checking::predicates::position;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

OnMainCarriagewayRightLanePredicate::OnMainCarriagewayRightLanePredicate(bool negated)
    : RegionDependentPredicate(negated) {}

std::vector<BaseSet> OnMainCarriagewayRightLanePredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (region_on_mcw_right_lane(region)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

std::vector<BaseSet> OnMainCarriagewayRightLanePredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) const {
    if (!region_on_mcw_right_lane(region)) {
        return {std::move(base_set)};
    } else {
        return {};
    }
}

bool OnMainCarriagewayRightLanePredicate::region_on_mcw_right_lane(
    const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) {
    return std::ranges::any_of(region->get_lanelets(), [](const auto &pair) {
        auto lanelet = pair.second;
        return (lanelet->getAdjacentRight().adj == nullptr ||
                ((lanelet->getAdjacentRight().adj != nullptr) && (!lanelet->getAdjacentRight().oppositeDir) &&
                 !lanelet->getAdjacentRight().adj->hasLaneletType(LaneletType::mainCarriageWay))) &&
               lanelet->hasLaneletType(LaneletType::mainCarriageWay);
        ;
    });
}
