#include "test_polygon.hpp"

void PolygonTest::SetUp() { polygon_halfspace_special = reach_flow::Polygon{-10, -10, 10, 10}; }

bool PolygonTest::vertex_in_vertices(const reach_flow::Vertex &vertex,
                                     const std::vector<reach_flow::Vertex> &vertices) {
    auto result = std::find(vertices.begin(), vertices.end(), vertex) != vertices.end();

    if (!result) {
        std::cout << "Vertex (" << vertex.x << ", " << vertex.y << ") is not included!" << std::endl;
    }
    return result;
}

TEST_F(PolygonTest, ConstructorThrows) {
    // creating polygons with less than three vertices throws exception
    std::vector<reach_flow::Vertex> vec_vertices = {{0, 0}, {10, 10}};
    ASSERT_THROW(reach_flow::Polygon{vec_vertices}, std::invalid_argument);
}

TEST_F(PolygonTest, InitBoundingBox) {
    // has correct bounding box upon initialization
    std::vector<reach_flow::Vertex> vec_vertices = {{0, 0}, {5, -5}, {10, 10}};
    auto polygon = reach_flow::Polygon{vec_vertices};
    ASSERT_EQ(polygon.bounding_box(), std::tuple(0, -5, 10, 10));
}

TEST_F(PolygonTest, Convexification) {
    std::vector<reach_flow::Vertex> vec_vertices = {{0, 0}, {5, -5}, {10, 10}, {5, 2}, {5, -2}};
    auto polygon = reach_flow::Polygon{vec_vertices};
    polygon.convexify();

    std::vector<reach_flow::Vertex> vec_vertices_expected = {{0, 0}, {5, -5}, {10, 10}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon.vertices()));
    }
    ASSERT_EQ(polygon.vertices().size(), 3);
}

TEST_F(PolygonTest, LinearMapping) {
    std::vector<reach_flow::Vertex> vec_vertices = {{10, 0}, {30, 0}, {30, 20}, {10, 20}};
    auto polygon = reach_flow::Polygon{vec_vertices};

    polygon.linear_mapping(1, 0.1, 0, 1);

    std::vector<reach_flow::Vertex> vec_vertices_expected = {{10, 0}, {30, 0}, {32, 20}, {12, 20}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, polygon.vertices()));
    }
}

TEST_F(PolygonTest, MinkowskiSum1) {
    std::vector<reach_flow::Vertex> vec_vertices = {{-1, -1}, {1, -1}, {0, 1}};
    auto poly1 = std::make_shared<reach_flow::Polygon>(vec_vertices);
    poly1->convexify();

    vec_vertices = {{3, -1},
                    {5, -1},
                    {
                        5,
                        1,
                    },
                    {3, 1}};
    auto poly2 = reach_flow::Polygon(vec_vertices);
    poly2.convexify();

    poly2.minkowski_sum(poly1);

    std::vector<reach_flow::Vertex> vec_vertices_expected = {{2, -2}, {6, -2}, {6, 0}, {5, 2}, {3, 2}, {2, 0}, {2, -2}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, poly2.vertices()));
    }
}

TEST_F(PolygonTest, MinkowskiSum2) {
    std::vector<reach_flow::Vertex> vec_vertices = {{10, 0},
                                                    {30, 0},
                                                    {
                                                        70,
                                                        20,
                                                    },
                                                    {50, 20}};
    auto poly1 = std::make_shared<reach_flow::Polygon>(vec_vertices);
    poly1->convexify();

    vec_vertices = {{4, 4}, {4, 2}, {0, -2}, {-4, -4}, {-4, -2}, {0, 2}};
    auto poly2 = reach_flow::Polygon(vec_vertices);
    poly2.convexify();

    poly2.minkowski_sum(poly1);

    std::vector<reach_flow::Vertex> vec_vertices_expected = {{6, -4},   {26, -4},  {70, 18.}, {74, 22.},
                                                             {74, 24.}, {54, 24.}, {10, 2.},  {6, -2}};
    for (auto &vertex_expected : vec_vertices_expected) {
        ASSERT_TRUE(vertex_in_vertices(vertex_expected, poly2.vertices()));
    }
}

TEST_F(PolygonTest, IntersectHalfspaceGeneralCase) {
    std::vector<reach_flow::Vertex> vec_vertices = {{10, 0}, {30, 0}, {30, 20}, {10, 20}};
    auto p = reach_flow::Polygon{vec_vertices};
    // first cut
    p.intersect_halfspace(1, -1, 20);
    std::vector<reach_flow::Vertex> vec_vertices_expected = {{20, 0}, {30, 10}};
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
    std::vector<reach_flow::Vertex> vec_vertices_expected = {{5, -10}, {-10, -10}, {-10, 10}, {5, 10}};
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
    std::vector<reach_flow::Vertex> vec_vertices_expected = {{10, -10}, {-5, -10}, {-5, 10}, {10, 10}};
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
    std::vector<reach_flow::Vertex> vec_vertices_expected = {{-10, -10}, {-10, 5}, {-10, 5}, {10, -10}};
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
    std::vector<reach_flow::Vertex> vec_vertices_expected = {{-10, -5}, {-10, 10}, {10, 10}, {10, -5}};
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
