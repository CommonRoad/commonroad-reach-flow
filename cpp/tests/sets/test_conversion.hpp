#pragma once

#include "cr_reach_flow/sets/conversion.hpp"

#include <gtest/gtest.h>

class CoordinateTransformationTest : public testing::Test {
  protected:
    geometry::EigenPolyline ref_path{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {50, 0}};
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_eps2_large =
        std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path, 20, 0.1, 3);
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_eps2_little =
        std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path, 20, 0.1, 0.001);
    static constexpr double tolerance = 1E-6;
};
