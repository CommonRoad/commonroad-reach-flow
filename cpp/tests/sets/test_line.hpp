#pragma once

#include "cr_reach_flow/sets/line.hpp"

#include <gtest/gtest.h>

class LineTest : public testing::Test {
  protected:
    const reach_flow::sets::Line line_horizontal{0, 1, -1}; // y = 1
    const reach_flow::sets::Line line_vertical{1, 0, -1};   // x = 1
    const reach_flow::sets::Line line_y_eq_x{1, -1, 0};     // y = x
};
