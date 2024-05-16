#pragma once

#include "cr_reach_flow/layers/repartition/helper/sweep_line.hpp"

#include <gtest/gtest.h>

#include <vector>

class EventTest : public testing::Test {
  protected:
    EventTest();

    std::vector<reach_flow::layers::repartition::helper::Event> events;
};

class SweepLineTest : public testing::Test {
  protected:
    reach_flow::layers::repartition::helper::SweepLine sweep_line{};
};
