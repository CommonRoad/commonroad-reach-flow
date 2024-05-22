#pragma once

#include "cr_reach_flow/model_checking/spot_helper.hpp"

#include <gtest/gtest.h>
#include <spot/tl/formula.hh>
#include <spot/tl/parse.hh>

class SpotUtilityTest : public testing::Test {
  protected:
    SpotUtilityTest();

    const spot::formula conjunction;
    const spot::formula disjunction;
    const spot::formula implication;
    const spot::formula negated_conjunction;
    const spot::formula positive_literal;
    const spot::formula negative_literal;
    const spot::formula true_formula;
    const spot::formula false_formula;
    const spot::formula dnf;
};
