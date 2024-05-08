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
    EXPECT_EQ(origin, origin);
    EXPECT_EQ(origin, (Vertex{0, 0}));
    EXPECT_EQ(vertex01, (Vertex{0, 1}));
    EXPECT_EQ(vertex11, (Vertex{1, 1}));

    EXPECT_NE(origin, vertex01);
    EXPECT_NE(vertex01, vertex11);
    EXPECT_NE(vertex11, origin);
}

TEST_F(VertexTest, Addition) {
    EXPECT_EQ(origin + origin, origin);
    EXPECT_EQ(origin + vertex01, vertex01);
    EXPECT_EQ(vertex01 + origin, vertex01);
    EXPECT_EQ(vertex01 + vertex10, vertex11);
    EXPECT_EQ(vertex01 + vertex11, vertex12);
    EXPECT_EQ(vertex11 + vertex11, vertex22);
}

TEST_F(VertexTest, Subtraction) {
    EXPECT_EQ(origin - origin, origin);
    EXPECT_EQ(origin - vertex01, vertex0_1);
    EXPECT_EQ(vertex01 - origin, vertex01);
    EXPECT_EQ(vertex01 - vertex10, vertex_11);
    EXPECT_EQ(vertex01 - vertex11, vertex_10);
    EXPECT_EQ(vertex11 - vertex11, origin);
}

TEST_F(VertexTest, CompareAngle) {
    // comparison with the origin always returns false
    EXPECT_FALSE(Vertex::compare_angle(origin, vertex01));
    EXPECT_FALSE(Vertex::compare_angle(vertex01, origin));

    // comparison with counter-clockwise successor on the square around the origin always yields true
    EXPECT_TRUE(Vertex::compare_angle(vertex10, vertex11));
    EXPECT_TRUE(Vertex::compare_angle(vertex11, vertex01));
    EXPECT_TRUE(Vertex::compare_angle(vertex01, vertex_11));
    EXPECT_TRUE(Vertex::compare_angle(vertex_11, vertex_10));
    EXPECT_TRUE(Vertex::compare_angle(vertex_10, vertex_1_1));
    EXPECT_TRUE(Vertex::compare_angle(vertex_1_1, vertex0_1));
    EXPECT_TRUE(Vertex::compare_angle(vertex0_1, vertex1_1));

    // comparison with clockwise successor on the square around the origin always yields false
    EXPECT_FALSE(Vertex::compare_angle(vertex11, vertex10));
    EXPECT_FALSE(Vertex::compare_angle(vertex01, vertex11));
    EXPECT_FALSE(Vertex::compare_angle(vertex_11, vertex01));
    EXPECT_FALSE(Vertex::compare_angle(vertex_10, vertex_11));
    EXPECT_FALSE(Vertex::compare_angle(vertex_1_1, vertex_10));
    EXPECT_FALSE(Vertex::compare_angle(vertex0_1, vertex_1_1));
    EXPECT_FALSE(Vertex::compare_angle(vertex1_1, vertex0_1));

    // start of the angle measurement is the positive x-axis
    EXPECT_FALSE(Vertex::compare_angle(vertex1_1, vertex10));
    EXPECT_TRUE(Vertex::compare_angle(vertex10, vertex1_1));

    // comparison between quadrants
    EXPECT_TRUE(Vertex::compare_angle(vertex11, vertex_11));
    EXPECT_TRUE(Vertex::compare_angle(vertex_11, vertex_1_1));
    EXPECT_TRUE(Vertex::compare_angle(vertex_1_1, vertex1_1));
    EXPECT_FALSE(Vertex::compare_angle(vertex1_1, vertex11));

    // comparison within a quadrant
    EXPECT_TRUE(Vertex::compare_angle(vertex11, vertex12));
    EXPECT_FALSE(Vertex::compare_angle(vertex11, vertex21));

    // if vertices have the same angle, both directions compare false
    EXPECT_FALSE(Vertex::compare_angle(vertex11, vertex22));
    EXPECT_FALSE(Vertex::compare_angle(vertex22, vertex11));
}
