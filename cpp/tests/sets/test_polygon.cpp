#include "test_polygon.hpp"

#include "cr_reach_flow/sets/rectangle.hpp"

using namespace reach_flow::sets;

void PolygonTest::SetUp() { polygon_halfspace_special = Polygon{-10, -10, 10, 10}; }

bool PolygonTest::vertex_in_vertices(const Vertex &vertex, const std::vector<Vertex> &vertices) {
    auto result = std::find(vertices.begin(), vertices.end(), vertex) != vertices.end();

    if (!result) {
        std::cout << "Vertex (" << vertex.x << ", " << vertex.y << ") is not included!" << std::endl;
    }
    return result;
}

TEST_F(PolygonTest, ConstructorThrows) {
    // creating polygons with less than three vertices throws exception
    std::vector<Vertex> vec_vertices = {{0, 0}, {10, 10}};
    ASSERT_THROW(Polygon{vec_vertices}, std::invalid_argument);
}

TEST_F(PolygonTest, InitBoundingBox) {
    // has correct bounding box upon initialization
    std::vector<Vertex> vec_vertices = {{0, 0}, {5, -5}, {10, 10}};
    auto polygon = Polygon{vec_vertices};
    ASSERT_EQ(polygon.bounding_box(), Rectangle(0, -5, 10, 10));
}

TEST_F(PolygonTest, ConvexUnion) {
    auto polygon_a = Polygon{{{0, 0}, {5, -5}, {10, 10}}};
    auto polygon_b = Polygon{{{0, 10}, {5, 10}, {2, 15}}};
    auto polygon_c = Polygon{{{1, 1}, {4, -4}, {9, 9}}};

    auto unified_ab = Polygon::convex_union({polygon_a, polygon_b});
    std::vector<Vertex> expected_vertices_ab = {{0, 0}, {5, -5}, {10, 10}, {0, 10}, {2, 15}};
    ASSERT_EQ(unified_ab.vertices().size(), expected_vertices_ab.size());
    for (const auto &vertex : expected_vertices_ab) {
        ASSERT_TRUE(vertex_in_vertices(vertex, unified_ab.vertices()));
    }

    auto unified_ac = Polygon::convex_union({polygon_a, polygon_c});
    std::vector<Vertex> expected_vertices_ac = {{0, 0}, {5, -5}, {10, 10}};
    ASSERT_EQ(unified_ac.vertices().size(), expected_vertices_ac.size());
    for (const auto &vertex : expected_vertices_ac) {
        ASSERT_TRUE(vertex_in_vertices(vertex, unified_ac.vertices()));
    }
}

TEST_F(PolygonTest, Convexification) {
    std::vector<Vertex> vec_vertices = {{0, 0}, {5, -5}, {10, 10}, {5, 2}, {5, -2}};
    auto polygon = Polygon{vec_vertices};
    polygon.convexify();

    std::vector<Vertex> vec_vertices_expected = {{0, 0}, {5, -5}, {10, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon.vertices()));
    }
    ASSERT_EQ(polygon.vertices().size(), 3);
}

TEST_F(PolygonTest, LinearMapping) {
    std::vector<Vertex> vec_vertices = {{10, 0}, {30, 0}, {30, 20}, {10, 20}};
    auto polygon = Polygon{vec_vertices};

    polygon.linear_mapping(1, 0.1, 0, 1);

    std::vector<Vertex> vec_vertices_expected = {{10, 0}, {30, 0}, {32, 20}, {12, 20}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon.vertices()));
    }
}

TEST_F(PolygonTest, MinkowskiSum1) {
    std::vector<Vertex> vec_vertices = {{-1, -1}, {1, -1}, {0, 1}};
    Polygon poly1{std::move(vec_vertices)};
    poly1.convexify();

    vec_vertices = {{3, -1}, {5, -1}, {5, 1}, {3, 1}};
    Polygon poly2{std::move(vec_vertices)};
    poly2.convexify();

    poly2.minkowski_sum(poly1);

    std::vector<Vertex> vec_vertices_expected = {{2, -2}, {6, -2}, {6, 0}, {5, 2}, {3, 2}, {2, 0}, {2, -2}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, poly2.vertices()));
    }
}

TEST_F(PolygonTest, MinkowskiSum2) {
    std::vector<Vertex> vec_vertices = {{10, 0}, {30, 0}, {70, 20}, {50, 20}};
    Polygon poly1{std::move(vec_vertices)};
    poly1.convexify();

    vec_vertices = {{4, 4}, {4, 2}, {0, -2}, {-4, -4}, {-4, -2}, {0, 2}};
    Polygon poly2{std::move(vec_vertices)};
    poly2.convexify();

    poly2.minkowski_sum(poly1);

    std::vector<Vertex> vec_vertices_expected = {{6, -4},   {26, -4},  {70, 18.}, {74, 22.},
                                                 {74, 24.}, {54, 24.}, {10, 2.},  {6, -2}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, poly2.vertices()));
    }
}

TEST_F(PolygonTest, IntersectHalfspaceGeneralCase) {
    std::vector<Vertex> vec_vertices = {{10, 0}, {30, 0}, {30, 20}, {10, 20}};
    auto p = Polygon{vec_vertices};
    // first cut
    p.intersect_halfspace(1, -1, 20);
    std::vector<Vertex> vec_vertices_expected = {{20, 0}, {30, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, p.vertices()));
    }

    // second cut
    p.intersect_halfspace(0.5, 1, 25);
    vec_vertices_expected = {{10, 20}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, p.vertices()));
    }

    // third cut
    p.intersect_halfspace(-2, -1, -30);
    vec_vertices_expected = {{10, 10}, {15, 0}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, p.vertices()));
    }

    // final result
    vec_vertices_expected = {{15, 0}, {20, 0}, {30, 10}, {10, 20}, {10, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, p.vertices()));
    }
}

TEST_F(PolygonTest, IntersectHalfspaceVertical1) {
    // vertical halfspace: ax <= c, b = 0 and a > 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(2, 0, 10);
    std::vector<Vertex> vec_vertices_expected = {{5, -10}, {-10, -10}, {-10, 10}, {5, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // second cut
    polygon_halfspace_special.intersect_halfspace(2, 0, 0);
    vec_vertices_expected = {{0, -10}, {-10, -10}, {-10, 10}, {0, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // third cut
    polygon_halfspace_special.intersect_halfspace(2, 0, -10);
    vec_vertices_expected = {{-5, -10}, {-10, -10}, {-10, 10}, {-5, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }
}

TEST_F(PolygonTest, IntersectHalfspaceVertical2) {
    // vertical halfspace: ax <= c, b = 0 and a < 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(-2, 0, 10);
    std::vector<Vertex> vec_vertices_expected = {{10, -10}, {-5, -10}, {-5, 10}, {10, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // second cut
    polygon_halfspace_special.intersect_halfspace(-2, 0, 0);
    vec_vertices_expected = {{10, -10}, {0, -10}, {0, 10}, {10, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // third cut
    polygon_halfspace_special.intersect_halfspace(-2, 0, -10);
    vec_vertices_expected = {{10, -10}, {5, -10}, {5, 10}, {10, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }
}

TEST_F(PolygonTest, IntersectHalfspaceHorizontal1) {
    // horizontal halfspace: by <= c, a = 0 and b > 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(0, 2, 10);
    std::vector<Vertex> vec_vertices_expected = {{-10, -10}, {-10, 5}, {-10, 5}, {10, -10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // second cut
    polygon_halfspace_special.intersect_halfspace(0, 2, 0);
    vec_vertices_expected = {{-10, -10}, {-10, 0}, {10, 0}, {10, -10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // third cut
    polygon_halfspace_special.intersect_halfspace(0, 2, -10);
    vec_vertices_expected = {{-10, -10}, {-10, -5}, {10, -5}, {10, -10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }
}

TEST_F(PolygonTest, IntersectHalfspaceHorizontal2) {
    // horizontal halfspace: by <= c, a = 0 and b < 0
    // first cut
    polygon_halfspace_special.intersect_halfspace(0, -2, 10);
    std::vector<Vertex> vec_vertices_expected = {{-10, -5}, {-10, 10}, {10, 10}, {10, -5}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // second cut
    polygon_halfspace_special.intersect_halfspace(0, -2, 0);
    vec_vertices_expected = {{-10, 0}, {-10, 10}, {10, 10}, {10, 0}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }

    // third cut
    polygon_halfspace_special.intersect_halfspace(0, -2, -10);
    vec_vertices_expected = {{-10, 5}, {-10, 10}, {10, 10}, {10, 5}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon_halfspace_special.vertices()));
    }
}
