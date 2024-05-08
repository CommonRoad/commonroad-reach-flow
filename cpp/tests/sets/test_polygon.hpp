#pragma once

#include "cr_reach_flow/sets/polygon.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <gtest/gtest.h>

class PolygonTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    reach_flow::sets::Polygon polygon_halfspace_special;
};
