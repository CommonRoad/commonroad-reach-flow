#include "test_rectangle.hpp"

using namespace reach_flow::sets;

void RectangleTest::SetUp() { rectangle = Rectangle{1, 1, 4, 5}; }

TEST_F(RectangleTest, Center) {
    auto v = rectangle.center();
    ASSERT_DOUBLE_EQ(v.x, 2.5);
    ASSERT_DOUBLE_EQ(v.y, 3);
}

TEST_F(RectangleTest, Diagonal) {
    ASSERT_DOUBLE_EQ(rectangle.diagonal_squared(), 25);
    ASSERT_DOUBLE_EQ(rectangle.diagonal(), 5);
}

TEST_F(RectangleTest, Intersects) {
    // this contained
    ASSERT_TRUE(rectangle.intersects(Rectangle{0, 0, 5, 6}));
    // other contained
    ASSERT_TRUE(rectangle.intersects(Rectangle{2, 2, 3, 4}));
    // touching side
    ASSERT_TRUE(rectangle.intersects(Rectangle{0, 1, 1, 7}));
    // touching corner
    ASSERT_TRUE(rectangle.intersects(Rectangle{4, 5, 6, 7}));
    // overlap
    ASSERT_TRUE(rectangle.intersects(Rectangle{3, 4, 6, 6}));

    // not intersecting
    ASSERT_FALSE(rectangle.intersects(Rectangle{5, 5, 6, 6}));
}
