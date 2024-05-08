#include "test_rectangle.hpp"

using namespace reach_flow::sets;

void RectangleTest::SetUp() { rectangle = Rectangle{1, 1, 4, 5}; }

TEST_F(RectangleTest, Center) {
    auto center = rectangle.center();
    EXPECT_DOUBLE_EQ(center.x, 2.5);
    EXPECT_DOUBLE_EQ(center.y, 3);
}

TEST_F(RectangleTest, Diagonal) {
    EXPECT_DOUBLE_EQ(rectangle.diagonal_squared(), 25);
    EXPECT_DOUBLE_EQ(rectangle.diagonal(), 5);
}

TEST_F(RectangleTest, Intersects) {
    // this contained
    EXPECT_TRUE(rectangle.intersects(Rectangle{0, 0, 5, 6}));
    // other contained
    EXPECT_TRUE(rectangle.intersects(Rectangle{2, 2, 3, 4}));
    // touching side
    EXPECT_TRUE(rectangle.intersects(Rectangle{0, 1, 1, 7}));
    // touching corner
    EXPECT_TRUE(rectangle.intersects(Rectangle{4, 5, 6, 7}));
    // overlap
    EXPECT_TRUE(rectangle.intersects(Rectangle{3, 4, 6, 6}));

    // not intersecting
    EXPECT_FALSE(rectangle.intersects(Rectangle{5, 5, 6, 6}));
}
