#include "test_point_mass_propagator.hpp"

#include <gmock/gmock.h>

using reach_flow::sets::Rectangle;
using testing::UnorderedElementsAreArray;

PointMassPropagatorTest::PointMassPropagatorTest()
    : base_set_unlimited({10, 0, 30, 10}, {10, 0, 30, 5}), base_set_velocity_limited({10, 0, 30, 17}, {10, 0, 30, 9}),
      propagator(dt, params), propagator_base(dt, params) {}

TEST_F(PointMassPropagatorTest, PropagatePolygonLon) {
    auto &lon_polygon_unlimited = base_set_unlimited.lon_polygon();
    propagator_base.propagate_polygon(lon_polygon_unlimited, false);
    std::vector<reach_flow::sets::Vertex> vertices_expected = {{6, -4},  {26, -4}, {50, 8}, {54, 12},
                                                               {54, 14}, {34, 14}, {10, 2}, {6, -2}};
    EXPECT_THAT(lon_polygon_unlimited.vertices(), UnorderedElementsAreArray(vertices_expected));

    auto &lon_polygon_velocity_limited = base_set_velocity_limited.lon_polygon();
    propagator_base.propagate_polygon(lon_polygon_velocity_limited, false);
    vertices_expected = {{6, -4}, {26, -4}, {64, 15}, {68, 19}, {68, 20}, {46, 20}, {10, 2}, {6, -2}};
    EXPECT_THAT(lon_polygon_velocity_limited.vertices(), UnorderedElementsAreArray(vertices_expected));
}

TEST_F(PointMassPropagatorTest, PropagatePolygonLat) {
    auto &lat_polygon_unlimited = base_set_unlimited.lat_polygon();
    propagator_base.propagate_polygon(lat_polygon_unlimited, true);
    std::vector<reach_flow::sets::Vertex> vertices_expected = {{8, -2}, {28, -2}, {40, 4}, {42, 6},
                                                               {42, 7}, {22, 7},  {10, 1}, {8, -1}};
    EXPECT_THAT(lat_polygon_unlimited.vertices(), UnorderedElementsAreArray(vertices_expected));

    auto &lat_polygon_velocity_limited = base_set_velocity_limited.lat_polygon();
    propagator_base.propagate_polygon(lat_polygon_velocity_limited, true);
    vertices_expected = {{8, -2}, {28, -2}, {48, 8}, {50, 10}, {28, 10}, {10, 1}, {8, -1}};
    EXPECT_THAT(lat_polygon_velocity_limited.vertices(), UnorderedElementsAreArray(vertices_expected));
}

TEST_F(PointMassPropagatorTest, Process) {
    auto node = reach_flow::nodes::SemanticReachNode(base_set_unlimited, {0, 1});
    auto nodes = propagator.process(0, node, false);
    ASSERT_EQ(nodes.size(), 1);
    EXPECT_THAT(nodes[0].get_parent_ids(), UnorderedElementsAreArray({0, 1}));
    EXPECT_EQ(nodes[0].get_set().position_rectangle(), (Rectangle{6, 8, 54, 42}));
    EXPECT_EQ(nodes[0].get_set().lon_polygon().bounding_box(), (Rectangle{6, -4, 54, 14}));
    EXPECT_EQ(nodes[0].get_set().lat_polygon().bounding_box(), (Rectangle{8, -2, 42, 7}));
}

TEST_F(PointMassPropagatorTest, Initialize) {
    auto node = reach_flow::nodes::SemanticReachNode(base_set_unlimited, {0, 1});
    auto base_set_copy = base_set_unlimited;
    auto nodes = propagator.process(0, node, true);
    ASSERT_EQ(nodes.size(), 1);
    EXPECT_THAT(nodes[0].get_parent_ids(), UnorderedElementsAreArray({0, 1}));

    // Base set should not be modified
    EXPECT_EQ(nodes[0].get_set().position_rectangle(), base_set_copy.position_rectangle());
    EXPECT_EQ(nodes[0].get_set().lon_polygon().bounding_box(), base_set_copy.lon_polygon().bounding_box());
    EXPECT_EQ(nodes[0].get_set().lat_polygon().bounding_box(), base_set_copy.lat_polygon().bounding_box());
}

TEST_F(PointMassPropagatorTest, ProcessAll) {
    auto node1 = reach_flow::nodes::SemanticReachNode(base_set_unlimited, {0, 1});
    auto node2 = reach_flow::nodes::SemanticReachNode(base_set_velocity_limited, {3});
    auto nodes = std::vector<reach_flow::nodes::SemanticReachNode>{node1, node2};
    auto nodes_processed = propagator.process_all(0, nodes, false);
    ASSERT_EQ(nodes_processed.size(), 2);
    EXPECT_THAT(nodes_processed[0].get_parent_ids(), UnorderedElementsAreArray({0, 1}));
    EXPECT_THAT(nodes_processed[1].get_parent_ids(), UnorderedElementsAreArray({3}));
}

TEST_F(PointMassPropagatorTest, InitializeAll) {
    auto node1 = reach_flow::nodes::SemanticReachNode(base_set_unlimited, {0, 1});
    auto node2 = reach_flow::nodes::SemanticReachNode(base_set_velocity_limited, {3});
    auto nodes = std::vector<reach_flow::nodes::SemanticReachNode>{node1, node2};
    auto nodes_copy = nodes;
    auto nodes_processed = propagator.process_all(0, nodes, true);
    ASSERT_EQ(nodes_processed.size(), 2);
    EXPECT_THAT(nodes_processed[0].get_parent_ids(), UnorderedElementsAreArray({0, 1}));
    EXPECT_THAT(nodes_processed[1].get_parent_ids(), UnorderedElementsAreArray({3}));

    // Base sets should not be modified
    for (size_t i = 0; i < nodes.size(); ++i) {
        EXPECT_EQ(nodes_processed[i].get_set().position_rectangle(), nodes_copy[i].get_set().position_rectangle());
        EXPECT_EQ(nodes_processed[i].get_set().lon_polygon().bounding_box(),
                  nodes_copy[i].get_set().lon_polygon().bounding_box());
        EXPECT_EQ(nodes_processed[i].get_set().lat_polygon().bounding_box(),
                  nodes_copy[i].get_set().lat_polygon().bounding_box());
    }
}
