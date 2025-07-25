#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/post_processors/pruning/semantic_final_state_pruner.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class SemanticFinalStatePrunerTest : public testing::Test {
  protected:
    static inline const reach_flow::model_checking::AutState accepting_state{0};
    static inline const reach_flow::model_checking::AutState non_accepting_state{1};

    void SetUp() override;

    const reach_flow::sets::BaseSet base_set{{0, 0, 1, 1}, {2, 2, 3, 3}};

    const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton{
        std::make_shared<reach_flow::model_checking::FiniteAutomaton>(std::vector<std::string>{"F a"})};

    const reach_flow::post_processors::pruning::SemanticFinalStatePruner<reach_flow::nodes::DynamicReachNode>
        semantic_final_state_pruner{automaton};
};
