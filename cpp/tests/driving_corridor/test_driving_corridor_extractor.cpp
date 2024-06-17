#include "test_driving_corridor_extractor.hpp"

#include <commonroad_cpp/geometry/circle.h>

#include <gmock/gmock.h>

using namespace reach_flow::driving_corridor;

using reach_flow::nodes::DynamicReachNode;
using testing::UnorderedElementsAre;

DrivingCorridorExtractorTest::DrivingCorridorExtractorTest()
    : reach_graph({{0,
                    {std::make_shared<DynamicReachNode>(base_set11, std::unordered_set<size_t>{}),
                     std::make_shared<DynamicReachNode>(base_set12, std::unordered_set<size_t>{}),
                     std::make_shared<DynamicReachNode>(base_set13, std::unordered_set<size_t>{})}},
                   {1,
                    {std::make_shared<DynamicReachNode>(base_set2, std::unordered_set<size_t>{0, 1, 2}),
                     std::make_shared<DynamicReachNode>(base_set3, std::unordered_set<size_t>{1, 2})}}}) {}

TEST_F(DrivingCorridorExtractorTest, Extract) {
    auto driving_corridors = extractor.extract(reach_graph);
    EXPECT_EQ(driving_corridors.size(), 3);
}

TEST_F(DrivingCorridorExtractorTest, ExtractShape) {
    auto circle = std::make_shared<Circle>(0.2);
    circle->setCenter(0.5, 2.5);
    auto driving_corridors = extractor.extract(reach_graph, circle);
    EXPECT_EQ(driving_corridors.size(), 1);
}
