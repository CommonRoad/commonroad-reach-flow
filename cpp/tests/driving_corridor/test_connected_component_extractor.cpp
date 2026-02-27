#include "test_connected_component_extractor.hpp"

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::driving_corridor;

using reach_flow::model_checking::AutStateSet;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::SemanticReachNode;
using testing::UnorderedElementsAre;

ConnectedComponentExtractorTest::ConnectedComponentExtractorTest()
    : group_reach_nodes({std::make_shared<SemanticReachNode>(base_sets.base_set11, std::unordered_set<size_t>{},
                                                             AutStateSet{{1}}, AutStateSet{{2}}),
                         std::make_shared<SemanticReachNode>(base_sets.base_set12, std::unordered_set<size_t>{},
                                                             AutStateSet{{1}}, AutStateSet{{2}}),
                         std::make_shared<SemanticReachNode>(base_sets.base_set13, std::unordered_set<size_t>{},
                                                             AutStateSet{{1}}, AutStateSet{{1}}),
                         std::make_shared<SemanticReachNode>(base_sets.base_set2, std::unordered_set<size_t>{},
                                                             AutStateSet{{1}}, AutStateSet{{1}}),
                         std::make_shared<SemanticReachNode>(base_sets.base_set3, std::unordered_set<size_t>{},
                                                             AutStateSet{{1}}, AutStateSet{{1}})}),
      no_group_reach_nodes({std::make_shared<CollisionReachNode>(base_sets.base_set11, std::unordered_set<size_t>{}),
                            std::make_shared<CollisionReachNode>(base_sets.base_set12, std::unordered_set<size_t>{}),
                            std::make_shared<CollisionReachNode>(base_sets.base_set13, std::unordered_set<size_t>{}),
                            std::make_shared<CollisionReachNode>(base_sets.base_set2, std::unordered_set<size_t>{}),
                            std::make_shared<CollisionReachNode>(base_sets.base_set3, std::unordered_set<size_t>{})}) {}

MATCHER(EqBoundingBox, "") {
    const auto &base_set1 = std::get<0>(arg)->get_set();
    const auto &base_set2 = std::get<1>(arg);
    return base_set1.position_rectangle() == base_set2.position_rectangle() &&
           base_set1.lon_polygon().bounding_box() == base_set2.lon_polygon().bounding_box() &&
           base_set1.lat_polygon().bounding_box() == base_set2.lat_polygon().bounding_box();
}

TEST_F(ConnectedComponentExtractorTest, NoGroup) {
    const auto conn_comps =
        ConnectedComponentExtractor<CollisionReachNode>::connected_components_by_annotation(no_group_reach_nodes);
    EXPECT_THAT(conn_comps, UnorderedElementsAre(std::unordered_set<size_t>{0, 1, 2}, std::unordered_set<size_t>{3},
                                                 std::unordered_set<size_t>{4}));
}

TEST_F(ConnectedComponentExtractorTest, Group) {
    const auto conn_comps =
        ConnectedComponentExtractor<SemanticReachNode>::connected_components_by_annotation(group_reach_nodes);
    EXPECT_THAT(conn_comps, UnorderedElementsAre(std::unordered_set<size_t>{0, 1}, std::unordered_set<size_t>{2},
                                                 std::unordered_set<size_t>{3}, std::unordered_set<size_t>{4}));
}
