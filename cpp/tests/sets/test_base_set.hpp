#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class BaseSetTest : public testing::Test {
  protected:
    reach_flow::sets::BaseSet base_set{{0, 0, 5, 10}, {7, -5, 15, 5}};
};
