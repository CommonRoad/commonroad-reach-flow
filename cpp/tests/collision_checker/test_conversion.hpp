#pragma once

#include <collision/narrowphase/rectangle_aabb.h>
#include <gtest/gtest.h>

class ConversionTest : public testing::Test {
  protected:
    static void expect_equal_aabb(const collision::RectangleAABB &aabb1, const collision::RectangleAABB &aabb2);
};
