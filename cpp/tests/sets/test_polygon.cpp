#include "test_polygon.hpp"

#include "cr_reach_flow/sets/rectangle.hpp"

#include <boost/geometry/io/wkt/read.hpp>
#include <gmock/gmock.h>

using testing::UnorderedElementsAre;
using testing::UnorderedElementsAreArray;
using namespace reach_flow::sets;

TEST_F(PolygonTest, ConstructorThrows) {
    // creating polygons with less than three vertices throws exception
    std::vector<Vertex> vec_vertices = {{0, 0}, {10, 10}};
    EXPECT_THROW(ReachPolygon{vec_vertices}, std::invalid_argument);
}

TEST_F(PolygonTest, InitBoundingBox) {
    // has correct bounding box upon initialization
    std::vector<Vertex> vec_vertices = {{0, 0}, {5, -5}, {10, 10}};
    auto polygon = ReachPolygon{vec_vertices};
    EXPECT_EQ(polygon.bounding_box(), (reach_flow::sets::Rectangle{0, -5, 10, 10}));
}

TEST_F(PolygonTest, ConvexUnion) {
    auto polygon_a = ReachPolygon{std::vector<Vertex>{{0, 0}, {5, -5}, {10, 10}}};
    auto polygon_b = ReachPolygon{std::vector<Vertex>{{0, 10}, {5, 10}, {2, 15}}};
    auto polygon_c = ReachPolygon{std::vector<Vertex>{{1, 1}, {4, -4}, {9, 9}}};

    auto unified_ab = ReachPolygon::convex_union({polygon_a, polygon_b});
    std::vector<Vertex> expected_vertices_ab = {{0, 0}, {5, -5}, {10, 10}, {0, 10}, {2, 15}};
    EXPECT_THAT(unified_ab.vertices(), UnorderedElementsAreArray(expected_vertices_ab));

    auto unified_ac = ReachPolygon::convex_union({polygon_a, polygon_c});
    std::vector<Vertex> expected_vertices_ac = {{0, 0}, {5, -5}, {10, 10}};
    EXPECT_THAT(unified_ac.vertices(), UnorderedElementsAreArray(expected_vertices_ac));
}

TEST_F(PolygonTest, Convexification) {
    std::vector<Vertex> vec_vertices = {{0, 0}, {5, -5}, {10, 10}, {5, 2}, {5, -2}};
    auto polygon = ReachPolygon{vec_vertices};
    polygon.convexify();

    std::vector<Vertex> vec_vertices_expected = {{0, 0}, {5, -5}, {10, 10}};
    EXPECT_THAT(polygon.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, LinearMapping) {
    std::vector<Vertex> vec_vertices = {{10, 0}, {30, 0}, {30, 20}, {10, 20}};
    auto polygon = ReachPolygon{vec_vertices};

    polygon.linear_mapping(1, 0.1, 0, 1);

    std::vector<Vertex> vec_vertices_expected = {{10, 0}, {30, 0}, {32, 20}, {12, 20}};
    EXPECT_THAT(polygon.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, MinkowskiSum1) {
    std::vector<Vertex> vec_vertices = {{-1, -1}, {1, -1}, {0, 1}};
    ReachPolygon poly1{std::move(vec_vertices)};
    poly1.convexify();

    vec_vertices = {{3, -1}, {5, -1}, {5, 1}, {3, 1}};
    ReachPolygon poly2{std::move(vec_vertices)};
    poly2.convexify();

    poly2.minkowski_sum(poly1);

    std::vector<Vertex> vec_vertices_expected = {{2, -2}, {6, -2}, {6, 0}, {5, 2}, {3, 2}, {2, 0}};
    EXPECT_THAT(poly2.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, MinkowskiSum2) {
    std::vector<Vertex> vec_vertices = {{10, 0}, {30, 0}, {70, 20}, {50, 20}};
    ReachPolygon poly1{std::move(vec_vertices)};
    poly1.convexify();

    vec_vertices = {{4, 4}, {4, 2}, {0, -2}, {-4, -4}, {-4, -2}, {0, 2}};
    ReachPolygon poly2{std::move(vec_vertices)};
    poly2.convexify();

    poly2.minkowski_sum(poly1);

    std::vector<Vertex> vec_vertices_expected = {{6, -4},   {26, -4},  {70, 18.}, {74, 22.},
                                                 {74, 24.}, {54, 24.}, {10, 2.},  {6, -2}};
    EXPECT_THAT(poly2.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, IntersectHalfspaceGeneralCase) {
    // Rectangle polygon
    std::vector<Vertex> vec_vertices = {{10, 0}, {30, 0}, {30, 20}, {10, 20}};
    auto polygon = ReachPolygon{vec_vertices};

    // first cut: remove bottom right corner
    polygon.intersect_halfspace(1, -1, 20);
    std::vector<Vertex> vec_vertices_expected = {{10, 0}, {30, 20}, {10, 20}, {20, 0}, {30, 10}};
    ASSERT_THAT(polygon.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // second cut: remove top right corner
    polygon.intersect_halfspace(0.5, 1, 25);
    vec_vertices_expected = {{10, 0}, {10, 20}, {20, 0}, {30, 10}};
    ASSERT_THAT(polygon.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // third cut: remove bottom left corner
    polygon.intersect_halfspace(-2, -1, -30);
    vec_vertices_expected = {{{10, 20}, {20, 0}, {30, 10}, {15, 0}, {10, 10}}};
    ASSERT_THAT(polygon.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, IntersectHalfspaceVertical1) {
    // vertical halfspace: ax <= c, b = 0 and a > 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(2, 0, 10);
    std::vector<Vertex> vec_vertices_expected = {{5, -10}, {-10, -10}, {-10, 10}, {5, 10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // second cut
    polygon_halfspace_special.intersect_halfspace(2, 0, 0);
    vec_vertices_expected = {{0, -10}, {-10, -10}, {-10, 10}, {0, 10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // third cut
    polygon_halfspace_special.intersect_halfspace(2, 0, -10);
    vec_vertices_expected = {{-5, -10}, {-10, -10}, {-10, 10}, {-5, 10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, IntersectHalfspaceVertical2) {
    // vertical halfspace: ax <= c, b = 0 and a < 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(-2, 0, 10);
    std::vector<Vertex> vec_vertices_expected = {{10, -10}, {-5, -10}, {-5, 10}, {10, 10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // second cut
    polygon_halfspace_special.intersect_halfspace(-2, 0, 0);
    vec_vertices_expected = {{10, -10}, {0, -10}, {0, 10}, {10, 10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // third cut
    polygon_halfspace_special.intersect_halfspace(-2, 0, -10);
    vec_vertices_expected = {{10, -10}, {5, -10}, {5, 10}, {10, 10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, IntersectHalfspaceHorizontal1) {
    // horizontal halfspace: by <= c, a = 0 and b > 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(0, 2, 10);
    std::vector<Vertex> vec_vertices_expected = {{-10, -10}, {-10, 5}, {10, 5}, {10, -10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // second cut
    polygon_halfspace_special.intersect_halfspace(0, 2, 0);
    vec_vertices_expected = {{-10, -10}, {-10, 0}, {10, 0}, {10, -10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // third cut
    polygon_halfspace_special.intersect_halfspace(0, 2, -10);
    vec_vertices_expected = {{-10, -10}, {-10, -5}, {10, -5}, {10, -10}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, IntersectHalfspaceHorizontal2) {
    // horizontal halfspace: by <= c, a = 0 and b < 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(0, -2, 10);
    std::vector<Vertex> vec_vertices_expected = {{-10, -5}, {-10, 10}, {10, 10}, {10, -5}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // second cut
    polygon_halfspace_special.intersect_halfspace(0, -2, 0);
    vec_vertices_expected = {{-10, 0}, {-10, 10}, {10, 10}, {10, 0}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));

    // third cut
    polygon_halfspace_special.intersect_halfspace(0, -2, -10);
    vec_vertices_expected = {{-10, 5}, {-10, 10}, {10, 10}, {10, 5}};
    ASSERT_THAT(polygon_halfspace_special.vertices(), UnorderedElementsAreArray(vec_vertices_expected));
}

TEST_F(PolygonTest, IntersectsPolygon) {
    const auto polygon = ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {18, 3}, {12, 8}, {3, 7}}};

    EXPECT_TRUE(polygon.intersects(polygon)); // Polygon intersects itself
    EXPECT_TRUE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {16, 3}, {12, 6}, {3, 7}}}));
    EXPECT_TRUE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{1, 1}, {1, 2}, {2, 2}, {2, 1}}}));
    EXPECT_TRUE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {19, 3}, {12, 9}, {3, 7}}}));
    EXPECT_TRUE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{1, 1}, {1, -2}, {-2, -2}, {-2, 1}}}));
    EXPECT_TRUE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {0, -2}, {-2, -2}, {-2, 0}}}));
    EXPECT_TRUE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {2, 0}, {2, -2}, {2, -2}}}));

    EXPECT_FALSE(polygon.intersects(ReachPolygon{std::vector<Vertex>{{-1, -1}, {-1, -2}, {-2, -2}, {-2, -1}}}));
}

TEST_F(PolygonTest, InteriorIntersectsPolygon) {
    const auto polygon = ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {18, 3}, {12, 8}, {3, 7}}};

    EXPECT_TRUE(polygon.interior_intersects(polygon)); // Polygon intersects its own interior
    EXPECT_TRUE(
        polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {16, 3}, {12, 6}, {3, 7}}}));
    EXPECT_TRUE(polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{1, 1}, {1, 2}, {2, 2}, {2, 1}}}));
    EXPECT_TRUE(
        polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {19, 3}, {12, 9}, {3, 7}}}));
    EXPECT_TRUE(polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{1, 1}, {1, -2}, {-2, -2}, {-2, 1}}}));

    EXPECT_FALSE(polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {0, -2}, {-2, -2}, {-2, 0}}}));
    EXPECT_FALSE(polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{0, 0}, {2, 0}, {2, -2}, {2, -2}}}));
    EXPECT_FALSE(
        polygon.interior_intersects(ReachPolygon{std::vector<Vertex>{{-1, -1}, {-1, -2}, {-2, -2}, {-2, -1}}}));
}

TEST_F(PolygonTest, ContainsPolygon) {
    const auto polygon = ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {18, 3}, {12, 8}, {3, 7}}};

    EXPECT_TRUE(polygon.contains(polygon)); // Polygon contains itself
    EXPECT_TRUE(polygon.contains(ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {16, 3}, {12, 6}, {3, 7}}}));
    EXPECT_TRUE(polygon.contains(ReachPolygon{std::vector<Vertex>{{1, 1}, {1, 2}, {2, 2}, {2, 1}}}));

    EXPECT_FALSE(polygon.contains(ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {19, 3}, {12, 9}, {3, 7}}}));
    EXPECT_FALSE(polygon.contains(ReachPolygon{std::vector<Vertex>{{-1, -1}, {-1, -2}, {-2, -2}, {-2, -1}}}));
}

TEST_F(PolygonTest, ContainsPoint) {
    const auto polygon = ReachPolygon{std::vector<Vertex>{{0, 0}, {15, 0}, {18, 3}, {12, 8}, {3, 7}}};

    EXPECT_TRUE(polygon.contains({18, 3})); // Vertex of the polygon
    EXPECT_TRUE(polygon.contains({16, 1})); // Point lies on an edge
    EXPECT_TRUE(polygon.contains({10, 4})); // Point in the middle of the polygon
    EXPECT_TRUE(polygon.contains({14, 6})); // Point lies close to edge

    EXPECT_FALSE(polygon.contains({8, 9}));  // Point lies far away
    EXPECT_FALSE(polygon.contains({2, 5}));  // Point lies close to an edge
    EXPECT_FALSE(polygon.contains({8, -1})); // Point lies below the polygon
}
