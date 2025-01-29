#include "test_filtering_driving_corridor_extractor.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::driving_corridor;

using reach_flow::driving_corridor::DrivingCorridor;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::reach_graph::ReachGraph;
using testing::UnorderedPointwise;

FilteringDrivingCorridorExtractorTest::FilteringDrivingCorridorExtractorTest()
    : reach_graph(ReachGraph<DynamicReachNode>::from_reach_nodes(
          {{0,
            {std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{})}},
           {1,
            {std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{0, 1, 2}),
             std::make_shared<DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{1, 2})}}})),
      lon_corridor(ReachGraph<DynamicReachNode>::from_reach_nodes(
          {{0,
            {std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{})}},
           {1, {std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{0, 1, 2})}}})),
      lon_trajectory({{0, 1.5}, {1, 0}}) {}

MATCHER(EqBoundingBox, "") {
    const auto &base_set1 = std::get<0>(arg)->get_set();
    const auto &base_set2 = std::get<1>(arg);
    return base_set1.position_rectangle() == base_set2.position_rectangle() &&
           base_set1.lon_polygon().bounding_box() == base_set2.lon_polygon().bounding_box() &&
           base_set1.lat_polygon().bounding_box() == base_set2.lat_polygon().bounding_box();
}

TEST_F(FilteringDrivingCorridorExtractorTest, Extract) {
    const auto driving_corridors = extractor.extract(reach_graph);
    ASSERT_EQ(driving_corridors.size(), 3);

    // This corridor must be first, since it is the largest by area
    const auto &corridor0 = driving_corridors[0];
    EXPECT_THAT(
        corridor0.get_nodes_at_step(0),
        UnorderedPointwise(EqBoundingBox(), {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}));
    EXPECT_THAT(corridor0.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));

    // This is the second-largest corridor
    const auto &corridor1 = driving_corridors[1];
    EXPECT_THAT(corridor1.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set13}));
    EXPECT_THAT(corridor1.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set3}));

    // This is the smallest corridor
    const auto &corridor2 = driving_corridors[2];
    EXPECT_THAT(corridor2.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set12}));
    EXPECT_THAT(corridor2.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set3}));

    // Extracting again should return no new corridors
    const auto more_corridors = extractor.extract(reach_graph);
    EXPECT_TRUE(more_corridors.empty());
}

TEST_F(FilteringDrivingCorridorExtractorTest, ExtractLateral) {
    const auto driving_corridors = extractor.extract_lateral(lon_corridor, lon_trajectory);
    ASSERT_EQ(driving_corridors.size(), 2);

    const auto &corridor0 = driving_corridors[0];
    EXPECT_THAT(corridor0.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set13}));
    EXPECT_THAT(corridor0.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));

    const auto &corridor1 = driving_corridors[1];
    EXPECT_THAT(corridor1.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set12}));
    EXPECT_THAT(corridor1.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));

    // Extracting again should return no new corridors
    const auto more_corridors = extractor.extract_lateral(lon_corridor, lon_trajectory);
    EXPECT_TRUE(more_corridors.empty());

    // But if we use the reach graph of the longitudinal corridor directly, we get a new corridor
    // (reason: base_set11 is not filtered out)
    const auto even_more_corridors = extractor.extract(lon_corridor.get_reach_graph());
    ASSERT_EQ(even_more_corridors.size(), 1);
    const auto &corridor2 = even_more_corridors[0];
    EXPECT_THAT(
        corridor2.get_nodes_at_step(0),
        UnorderedPointwise(EqBoundingBox(), {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}));
    EXPECT_THAT(corridor2.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));
}
