#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp"

#include <gtest/gtest.h>

struct LazyLexTester {
    const bool first;
    bool compute_first();
    bool called_first = false;

    const int second;
    int compute_second();
    bool called_second = false;

    const double third;
    double compute_third();
    bool called_third = false;

    const reach_flow::driving_corridor::cost_functions::LazyLexValue<bool, int, double> lazy_lex_value;

    explicit LazyLexTester(bool first = false, int second = 0, double third = 0.0);
};

class LazyLexValueTest : public testing::Test {
  protected:
    LazyLexValueTest();

    LazyLexTester value;
    LazyLexTester same;
    LazyLexTester smaller;
    LazyLexTester larger;
};
