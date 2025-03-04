#include "test_rectangle.hpp"

#include <commonroad_cpp/geometry/circle.h>
#include <commonroad_cpp/geometry/rectangle.h>

#include <gmock/gmock.h>

using testing::UnorderedElementsAre;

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
    EXPECT_TRUE(rectangle.intersects(reach_flow::sets::Rectangle{0, 0, 5, 6}));
    // other contained
    EXPECT_TRUE(rectangle.intersects(reach_flow::sets::Rectangle{2, 2, 3, 4}));
    // overlap
    EXPECT_TRUE(rectangle.intersects(reach_flow::sets::Rectangle{3, 4, 6, 6}));
    // touching side
    EXPECT_TRUE(rectangle.intersects(reach_flow::sets::Rectangle{0, 1, 1, 7}));
    // touching corner
    EXPECT_TRUE(rectangle.intersects(reach_flow::sets::Rectangle{4, 5, 6, 7}));

    // not intersecting
    EXPECT_FALSE(rectangle.intersects(reach_flow::sets::Rectangle{5, 5, 6, 6}));
}

TEST_F(RectangleTest, InteriorIntersects) {
    // this contained
    EXPECT_TRUE(rectangle.interior_intersects(reach_flow::sets::Rectangle{0, 0, 5, 6}));
    // other contained
    EXPECT_TRUE(rectangle.interior_intersects(reach_flow::sets::Rectangle{2, 2, 3, 4}));
    // overlap
    EXPECT_TRUE(rectangle.interior_intersects(reach_flow::sets::Rectangle{3, 4, 6, 6}));

    // touching side
    EXPECT_FALSE(rectangle.interior_intersects(reach_flow::sets::Rectangle{0, 1, 1, 7}));
    // touching corner
    EXPECT_FALSE(rectangle.interior_intersects(reach_flow::sets::Rectangle{4, 5, 6, 7}));
    // not intersecting
    EXPECT_FALSE(rectangle.interior_intersects(reach_flow::sets::Rectangle{5, 5, 6, 6}));
}

TEST_F(RectangleTest, IntersectsShape) {
    auto circle = std::make_shared<Circle>(0.5);

    circle->setCenter(0, 0);
    EXPECT_FALSE(rectangle.intersects(circle));

    circle->setCenter(3, 3);
    EXPECT_TRUE(rectangle.intersects(circle));

    circle->setCenter(0.5, 0.5);
    EXPECT_FALSE(rectangle.intersects(circle));

    circle->setCenter(0.7, 0.7);
    EXPECT_TRUE(rectangle.intersects(circle));

    auto rect = std::make_shared<Rectangle>(4, 2);
    EXPECT_THROW(rectangle.intersects(rect), std::invalid_argument);
}

TEST_F(RectangleTest, ConnectedComponents) {
    auto rectangles = std::vector<reach_flow::sets::Rectangle>{
        {0, 1, 0.8, 2}, {0, 0, 1, 1}, {1, 0, 2, 0.8}, {-10, -8, -5, -1}, {11, 4, 12, 5}};

    auto connected_components = reach_flow::sets::Rectangle::connected_components(rectangles);
    EXPECT_THAT(connected_components,
                UnorderedElementsAre(std::unordered_set<size_t>{0, 1, 2}, std::unordered_set<size_t>{3},
                                     std::unordered_set<size_t>{4}));
}
