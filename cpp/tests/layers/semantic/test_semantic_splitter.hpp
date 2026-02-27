#pragma once

#include "model_checking/predicates/predicate_test_setup.hpp"

#include "cr_reach_flow/layers/semantic/semantic_splitter.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class SemanticSplitterTest : public testing::Test {
  protected:
    static inline const reach_flow::model_checking::AutState init_state{0};
    static inline const reach_flow::model_checking::AutState succ_state{0};

    SemanticSplitterTest();

    void SetUp() override;

    TestEnvironments test_envs;

    std::string rule;
    std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> automaton =
        std::make_shared<reach_flow::model_checking::FiniteAutomaton>(std::vector<std::string>{rule});

    reach_flow::sets::BaseSet base_set1;
    reach_flow::sets::BaseSet base_set2;

    reach_flow::layers::semantic::SemanticSplitterBase semantic_splitter_base;
    reach_flow::layers::semantic::SemanticSplitter<reach_flow::nodes::SemanticReachNode> semantic_splitter;
};
