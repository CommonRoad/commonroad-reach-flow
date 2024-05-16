#pragma once

#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <gtest/gtest.h>

#include <vector>

class PositionRepartitionerTest : public testing::Test {
  protected:
    PositionRepartitionerTest();

    std::ostringstream logger_oss;

    reach_flow::layers::repartition::PositionRepartitionerBase repartitioner_base{0.2, 1};
    reach_flow::layers::repartition::PositionRepartitioner<reach_flow::nodes::SemanticReachNode> repartitioner{0.2, 1};

    const std::vector<reach_flow::sets::Rectangle> original_rectangles{
        {4, 0, 8, 4}, {4, 6, 8, 10}, {1, 3, 5, 7}, {7, 3, 11, 7}};
    const std::vector<reach_flow::sets::Rectangle> repartitioned_rectangles{{1, 3, 4, 7}, {4, 0, 5, 10}, {5, 6, 7, 10},
                                                                            {5, 0, 7, 4}, {7, 0, 8, 10}, {8, 3, 11, 7}};
    const std::vector<reach_flow::sets::BaseSet> base_sets{{{4, 10, 8, 20}, {0, -20, 4, -10}},
                                                           {{4, 20, 8, 30}, {6, -30, 10, -20}},
                                                           {{1, 17, 5, 27}, {3, -13, 7, -3}},
                                                           {{7, 17, 11, 27}, {3, -13, 7, -3}}};

    const std::vector<reach_flow::sets::Rectangle> original_rectangles_simple{{0, 0, 1, 2}, {1, 0, 2, 2}};
    const std::vector<reach_flow::sets::Rectangle> repartitioned_rectangles_simple{{0, 0, 2, 2}};
    const std::vector<reach_flow::sets::BaseSet> base_sets_simple{{{0, 10, 1, 20}, {0, -20, 2, -10}},
                                                                  {{1, 20, 2, 30}, {0, -30, 2, -20}}};
    std::vector<reach_flow::nodes::SemanticReachNode> nodes_simple;
};
