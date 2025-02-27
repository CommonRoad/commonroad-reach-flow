#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/model_checking/predicates/position/on_main_carriageway_left_lane_predicate.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class OnMainCarriagewayLeftLanePredicateTest : public testing::Test {
  protected:
    OnMainCarriagewayLeftLanePredicateTest();

    TestEnvironments test_envs;

    std::unique_ptr<reach_flow::model_checking::predicates::position::OnMainCarriagewayLeftLanePredicate> positive_pred;
    std::unique_ptr<reach_flow::model_checking::predicates::position::OnMainCarriagewayLeftLanePredicate> negative_pred;

    reach_flow::sets::BaseSet base_set;

    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_mcw_ll;
    std::shared_ptr<reach_flow::layers::semantic::regions::Region> region_no_mcw_ll;
};
