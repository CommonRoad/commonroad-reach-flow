#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"

#include <gtest/gtest.h>

class RectangleTest : public testing::Test {
  protected:
    const reach_flow::sets::Rectangle rectangle{1, 1, 4, 5};
};
