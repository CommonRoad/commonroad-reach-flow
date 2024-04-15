#pragma once

#include "cr_reach_flow/sets/base_set.hpp"

#include <gtest/gtest.h>

class BaseSetTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    reach_flow::sets::BaseSet base_set;
};
