#pragma once

#include "cr_reach_flow/executors/frontiers/helper/accumulating_lazy_lex_value.hpp"

#include <gtest/gtest.h>

struct AccumulatingLazyLexTester {
    const int non_accumulating;
    int compute_non_accumulating();
    bool called_non_accumulating = false;

    const double path_cost;
    double compute_path_cost();
    bool called_path_cost = false;

    const double current_cost;
    double compute_current_cost();
    bool called_current_cost = false;

    const double cost_heuristic;
    double compute_cost_heuristic();
    bool called_cost_heuristic = false;

    const reach_flow::executors::frontiers::helper::AccumulatingLazyLexValue<> acc_lazy_lex_value;
    const reach_flow::executors::frontiers::helper::AccumulatingLazyLexValue<int> acc_lazy_lex_value_with_non_acc;

    explicit AccumulatingLazyLexTester(int non_accumulating = 0, double path_cost = 0, double current_cost = 0.0,
                                       double cost_heuristic = 0.0);
};

class AccumulatingLazyLexValueTest : public testing::Test {
  protected:
    AccumulatingLazyLexValueTest();

    AccumulatingLazyLexTester value;
    AccumulatingLazyLexTester same;
    AccumulatingLazyLexTester smaller;
    AccumulatingLazyLexTester larger;
};
