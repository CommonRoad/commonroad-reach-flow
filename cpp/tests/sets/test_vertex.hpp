#pragma once

#include "cr_reach_flow/sets/vertex.hpp"

#include <gtest/gtest.h>

class VertexTest : public testing::Test {
  protected:
    const reach_flow::sets::Vertex origin{0, 0};

    const reach_flow::sets::Vertex vertex10{1, 0};
    const reach_flow::sets::Vertex vertex11{1, 1};
    const reach_flow::sets::Vertex vertex01{0, 1};
    const reach_flow::sets::Vertex vertex_11{-1, 1};
    const reach_flow::sets::Vertex vertex_10{-1, 0};
    const reach_flow::sets::Vertex vertex_1_1{-1, -1};
    const reach_flow::sets::Vertex vertex0_1{0, -1};
    const reach_flow::sets::Vertex vertex1_1{1, -1};

    const reach_flow::sets::Vertex vertex22{2, 2};
    const reach_flow::sets::Vertex vertex12{1, 2};
    const reach_flow::sets::Vertex vertex21{2, 1};
};
