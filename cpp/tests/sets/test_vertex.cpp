#include "test_vertex.hpp"

using namespace reach_flow::sets;

void VertexTest::SetUp() {
    origin = Vertex{0, 0};

    vertex10 = Vertex{1, 0};
    vertex11 = Vertex{1, 1};
    vertex01 = Vertex{0, 1};
    vertex_11 = Vertex{-1, 1};
    vertex_10 = Vertex{-1, 0};
    vertex_1_1 = Vertex{-1, -1};
    vertex0_1 = Vertex{0, -1};
    vertex1_1 = Vertex{1, -1};

    vertex22 = Vertex{2, 2};
    vertex12 = Vertex{1, 2};
    vertex21 = Vertex{2, 1};
}

TEST_F(VertexTest, Equality) {
    ASSERT_EQ(origin, origin);
    ASSERT_EQ(origin, (Vertex{0, 0}));
    ASSERT_EQ(vertex01, (Vertex{0, 1}));
    ASSERT_EQ(vertex11, (Vertex{1, 1}));

    ASSERT_NE(origin, vertex01);
    ASSERT_NE(vertex01, vertex11);
    ASSERT_NE(vertex11, origin);
}

TEST_F(VertexTest, Addition) {
    ASSERT_EQ(origin + origin, origin);
    ASSERT_EQ(origin + vertex01, vertex01);
    ASSERT_EQ(vertex01 + origin, vertex01);
    ASSERT_EQ(vertex01 + vertex10, vertex11);
    ASSERT_EQ(vertex01 + vertex11, vertex12);
    ASSERT_EQ(vertex11 + vertex11, vertex22);
}

TEST_F(VertexTest, Subtraction) {
    ASSERT_EQ(origin - origin, origin);
    ASSERT_EQ(origin - vertex01, vertex0_1);
    ASSERT_EQ(vertex01 - origin, vertex01);
    ASSERT_EQ(vertex01 - vertex10, vertex_11);
    ASSERT_EQ(vertex01 - vertex11, vertex_10);
    ASSERT_EQ(vertex11 - vertex11, origin);
}

TEST_F(VertexTest, CompareAngle) {
    // comparison with the origin always returns false
    ASSERT_FALSE(Vertex::compare_angle(origin, vertex01));
    ASSERT_FALSE(Vertex::compare_angle(vertex01, origin));

    // comparison with counter-clockwise successor on the square around the origin always yields true
    ASSERT_TRUE(Vertex::compare_angle(vertex10, vertex11));
    ASSERT_TRUE(Vertex::compare_angle(vertex11, vertex01));
    ASSERT_TRUE(Vertex::compare_angle(vertex01, vertex_11));
    ASSERT_TRUE(Vertex::compare_angle(vertex_11, vertex_10));
    ASSERT_TRUE(Vertex::compare_angle(vertex_10, vertex_1_1));
    ASSERT_TRUE(Vertex::compare_angle(vertex_1_1, vertex0_1));
    ASSERT_TRUE(Vertex::compare_angle(vertex0_1, vertex1_1));

    // comparison with clockwise successor on the square around the origin always yields false
    ASSERT_FALSE(Vertex::compare_angle(vertex11, vertex10));
    ASSERT_FALSE(Vertex::compare_angle(vertex01, vertex11));
    ASSERT_FALSE(Vertex::compare_angle(vertex_11, vertex01));
    ASSERT_FALSE(Vertex::compare_angle(vertex_10, vertex_11));
    ASSERT_FALSE(Vertex::compare_angle(vertex_1_1, vertex_10));
    ASSERT_FALSE(Vertex::compare_angle(vertex0_1, vertex_1_1));
    ASSERT_FALSE(Vertex::compare_angle(vertex1_1, vertex0_1));

    // start of the angle measurement is the positive x-axis
    ASSERT_FALSE(Vertex::compare_angle(vertex1_1, vertex10));
    ASSERT_TRUE(Vertex::compare_angle(vertex10, vertex1_1));

    // comparison between quadrants
    ASSERT_TRUE(Vertex::compare_angle(vertex11, vertex_11));
    ASSERT_TRUE(Vertex::compare_angle(vertex_11, vertex_1_1));
    ASSERT_TRUE(Vertex::compare_angle(vertex_1_1, vertex1_1));
    ASSERT_FALSE(Vertex::compare_angle(vertex1_1, vertex11));

    // comparison within a quadrant
    ASSERT_TRUE(Vertex::compare_angle(vertex11, vertex12));
    ASSERT_FALSE(Vertex::compare_angle(vertex11, vertex21));

    // if vertices have the same angle, both directions compare false
    ASSERT_FALSE(Vertex::compare_angle(vertex11, vertex22));
    ASSERT_FALSE(Vertex::compare_angle(vertex22, vertex11));
}
