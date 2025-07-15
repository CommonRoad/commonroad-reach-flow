#pragma once

#include "cr_reach_flow/sets/polygon.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <gtest/gtest.h>

class PolygonTest : public testing::Test {
  protected:
    reach_flow::sets::ReachPolygon polygon_halfspace_special{-10, -10, 10, 10};
};
