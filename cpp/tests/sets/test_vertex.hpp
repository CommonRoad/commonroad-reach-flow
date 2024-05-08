#pragma once

#include "cr_reach_flow/sets/vertex.hpp"

#include <gtest/gtest.h>

class VertexTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    reach_flow::sets::Vertex origin;
    reach_flow::sets::Vertex vertex10;
    reach_flow::sets::Vertex vertex11;
    reach_flow::sets::Vertex vertex01;
    reach_flow::sets::Vertex vertex_11;
    reach_flow::sets::Vertex vertex_10;
    reach_flow::sets::Vertex vertex_1_1;
    reach_flow::sets::Vertex vertex0_1;
    reach_flow::sets::Vertex vertex1_1;

    reach_flow::sets::Vertex vertex22;
    reach_flow::sets::Vertex vertex12;
    reach_flow::sets::Vertex vertex21;
};
