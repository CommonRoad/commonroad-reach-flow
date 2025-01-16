#include "test_driving_corridor_extractor.hpp"

#include <commonroad_cpp/geometry/circle.h>

#include <gmock/gmock.h>

using namespace reach_flow::driving_corridor;

using reach_flow::driving_corridor::DrivingCorridor;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::reach_graph::ReachGraph;
using testing::UnorderedPointwise;

DrivingCorridorExtractorTest::DrivingCorridorExtractorTest()
    : reach_graph({{0,
                    {std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
                     std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
                     std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{})}},
                   {1,
                    {std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{0, 1, 2}),
                     std::make_shared<DynamicReachNode>(base_sets.base_set3, std::unordered_set<size_t>{1, 2})}}}),
      lon_corridor(ReachGraph<DynamicReachNode>{
          {{0,
            {std::make_shared<DynamicReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
             std::make_shared<DynamicReachNode>(base_sets.base_set13, std::unordered_set<size_t>{})}},
           {1, {std::make_shared<DynamicReachNode>(base_sets.base_set2, std::unordered_set<size_t>{0, 1, 2})}}}}),
      lon_trajectory({{0, 1.5}, {1, 0}}), extractor() {}

MATCHER(EqBoundingBox, "") {
    const auto &base_set1 = std::get<0>(arg)->get_set();
    const auto &base_set2 = std::get<1>(arg);
    return base_set1.position_rectangle() == base_set2.position_rectangle() &&
           base_set1.lon_polygon().bounding_box() == base_set2.lon_polygon().bounding_box() &&
           base_set1.lat_polygon().bounding_box() == base_set2.lat_polygon().bounding_box();
}

// TEST_F(DrivingCorridorExtractorTest, Extract) {
//     const auto driving_corridors = extractor.extract(reach_graph);
//     ASSERT_EQ(driving_corridors.size(), 3);

//     // This corridor must be first, since it is the largest by area
//     const auto &corridor0 = driving_corridors[0];
//     EXPECT_THAT(
//         corridor0.get_nodes_at_step(0),
//         UnorderedPointwise(EqBoundingBox(), {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}));
//     EXPECT_THAT(corridor0.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));

//     // This is the second-largest corridor
//     const auto &corridor1 = driving_corridors[1];
//     EXPECT_THAT(corridor1.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set13}));
//     EXPECT_THAT(corridor1.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set3}));

//     // This is the smallest corridor
//     const auto &corridor2 = driving_corridors[2];
//     EXPECT_THAT(corridor2.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set12}));
//     EXPECT_THAT(corridor2.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set3}));
// }

// TEST_F(DrivingCorridorExtractorTest, ExtractShape) {
//     auto circle = std::make_shared<Circle>(0.2);
//     circle->setCenter(0.5, 3.5);
//     const auto driving_corridors = extractor.extract(reach_graph, circle);

//     ASSERT_EQ(driving_corridors.size(), 1);

//     const auto &corridor = driving_corridors[0];
//     EXPECT_THAT(
//         corridor.get_nodes_at_step(0),
//         UnorderedPointwise(EqBoundingBox(), {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}));
//     EXPECT_THAT(corridor.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));
// }

// TEST_F(DrivingCorridorExtractorTest, ExtractMax) {
//     const auto driving_corridors = extractor.extract(reach_graph, nullptr, 2);
//     ASSERT_EQ(driving_corridors.size(), 2);

//     const auto &corridor0 = driving_corridors[0];
//     EXPECT_THAT(
//         corridor0.get_nodes_at_step(0),
//         UnorderedPointwise(EqBoundingBox(), {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}));
//     EXPECT_THAT(corridor0.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));

//     const auto &corridor1 = driving_corridors[1];
//     EXPECT_THAT(corridor1.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set13}));
//     EXPECT_THAT(corridor1.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set3}));
// }

// TEST_F(DrivingCorridorExtractorTest, ExtractLateral) {
//     const auto driving_corridors = extractor.extract_lateral(lon_corridor, lon_trajectory);
//     ASSERT_EQ(driving_corridors.size(), 2);

//     const auto &corridor0 = driving_corridors[0];
//     EXPECT_THAT(corridor0.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set13}));
//     EXPECT_THAT(corridor0.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));

//     const auto &corridor1 = driving_corridors[1];
//     EXPECT_THAT(corridor1.get_nodes_at_step(0), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set12}));
//     EXPECT_THAT(corridor1.get_nodes_at_step(1), UnorderedPointwise(EqBoundingBox(), {base_sets.base_set2}));
// }
