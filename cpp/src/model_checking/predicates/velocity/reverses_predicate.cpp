#include "cr_reach_flow/model_checking/predicates/velocity/reverses_predicate.hpp"

#include <commonroad_cpp/obstacle/obstacle.h>

#include <spdlog/spdlog.h>

using namespace reach_flow::model_checking::predicates::velocity;

using geometry::CurvilinearCoordinateSystem;
using reach_flow::sets::BaseSet;

ReversesPredicate::ReversesPredicate(bool negated, double v_err) : RegionIndependentPredicate(negated), v_err(v_err) {}

std::vector<BaseSet> ReversesPredicate::restrict_base_set_positive(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    base_set.clamp_v_lon_max(-v_err);

    return {std::move(base_set)};
}

std::vector<BaseSet> ReversesPredicate::restrict_base_set_negative(
    int step, reach_flow::sets::BaseSet base_set, const std::shared_ptr<World> &world,
    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs) const {

    base_set.clamp_v_lon_min(-v_err);

    return {std::move(base_set)};
}
