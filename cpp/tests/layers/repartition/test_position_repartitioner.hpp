#pragma once

#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <gtest/gtest.h>

#include <vector>

class PositionRepartitionerTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    std::ostringstream logger_oss;

    reach_flow::layers::repartition::PositionRepartitionerBase repartitioner_base{0.2, 1};
    reach_flow::layers::repartition::PositionRepartitioner<reach_flow::nodes::SemanticReachNode> repartitioner{0.2, 1};

    std::vector<reach_flow::sets::Rectangle> original_rectangles;
    std::vector<reach_flow::sets::Rectangle> repartitioned_rectangles;
    std::vector<reach_flow::sets::BaseSet> base_sets;

    std::vector<reach_flow::sets::Rectangle> original_rectangles_simple;
    std::vector<reach_flow::sets::Rectangle> repartitioned_rectangles_simple;
    std::vector<reach_flow::sets::BaseSet> base_sets_simple;
    std::vector<reach_flow::nodes::SemanticReachNode> nodes_simple;
};
