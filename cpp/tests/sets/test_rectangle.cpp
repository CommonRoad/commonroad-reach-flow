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
