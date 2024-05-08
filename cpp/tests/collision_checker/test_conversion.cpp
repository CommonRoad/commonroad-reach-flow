#include "test_conversion.hpp"

#include "cr_reach_flow/collision_checker/conversion.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <Eigen/Dense>
#include <collision/narrowphase/rectangle_aabb.h>

using collision::RectangleAABB;
using reach_flow::sets::Rectangle;
namespace conversion = reach_flow::collision_checker::conversion;

void ConversionTest::expect_equal_aabb(const collision::RectangleAABB &aabb1, const collision::RectangleAABB &aabb2) {
    EXPECT_EQ(aabb1.r_x(), aabb2.r_x());
    EXPECT_EQ(aabb1.r_y(), aabb2.r_y());
    EXPECT_EQ(aabb1.center_x(), aabb2.center_x());
}

TEST_F(ConversionTest, RectToAABB) {
    expect_equal_aabb(*conversion::rect_to_aabb(Rectangle{-1, -1, 1, 1}), RectangleAABB{1, 1, Eigen::Vector2d{0, 0}});
    expect_equal_aabb(*conversion::rect_to_aabb(Rectangle{0, 0, 1, 1}),
                      RectangleAABB{0.5, 0.5, Eigen::Vector2d{0.5, 0.5}});
    expect_equal_aabb(*conversion::rect_to_aabb(Rectangle{5, 3, 9, 17}), RectangleAABB{2, 7, Eigen::Vector2d{7, 10}});
}

TEST_F(ConversionTest, AABBToRect) {
    EXPECT_EQ(conversion::aabb_to_rect(RectangleAABB{1, 1, Eigen::Vector2d{0, 0}}), (Rectangle{-1, -1, 1, 1}));
    EXPECT_EQ(conversion::aabb_to_rect(RectangleAABB{0.5, 0.5, Eigen::Vector2d{0.5, 0.5}}), (Rectangle{0, 0, 1, 1}));
    EXPECT_EQ(conversion::aabb_to_rect(RectangleAABB{2, 7, Eigen::Vector2d{7, 10}}), (Rectangle{5, 3, 9, 17}));
}

TEST_F(ConversionTest, AABBRectInverse) {
    auto rect = Rectangle{54, 31, 96, 150};
    auto aabb = *conversion::rect_to_aabb(rect);
    EXPECT_EQ(conversion::aabb_to_rect(aabb), rect);
}
