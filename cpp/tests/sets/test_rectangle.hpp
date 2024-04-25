#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"

#include <gtest/gtest.h>

class RectangleTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    reach_flow::sets::Rectangle rectangle;
};
