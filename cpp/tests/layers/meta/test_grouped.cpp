#include "test_grouped.hpp"

#include "cr_reach_flow/layers/meta/sequential.hpp"

#include <ranges>

using reach_flow::nodes::SemanticReachNode;
using testing::Return;
using testing::SizeIs;
using testing::UnorderedElementsAre;

GroupedTest::GroupedTest() : inner_layer(std::make_unique<MockLayer<SemanticReachNode>>()) {}

reach_flow::layers::meta::Grouped<reach_flow::nodes::SemanticReachNode, 0> GroupedTest::make_grouped() {
    return reach_flow::layers::meta::Grouped<reach_flow::nodes::SemanticReachNode, 0>{std::move(inner_layer)};
}

TEST_F(GroupedTest, Process) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{1}}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}, {{1}}, {{2}}};

    EXPECT_CALL(*inner_layer, process(time_step, testing::_, false))
        .WillOnce(Return(std::vector<SemanticReachNode>{node2}));

    auto grouped = make_grouped();

    auto result = grouped.process(time_step, node, false);
    auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
    EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{2}));
}

TEST_F(GroupedTest, Initialize) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{1}}};

    EXPECT_CALL(*inner_layer, process(time_step, testing::_, true)).WillOnce(Return(std::vector<SemanticReachNode>{}));

    auto grouped = make_grouped();

    auto result = grouped.process(time_step, node, true);
    EXPECT_TRUE(result.empty());
}

TEST_F(GroupedTest, ProcessAll) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{1}}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{1}}};
    auto node3 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{2}}};

    auto ret_node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}, {{0}}, {{1}}};
    auto ret_node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}, {{0}}, {{2}}};

    EXPECT_CALL(*inner_layer, process_all(time_step, SizeIs(2), false))
        .WillOnce(Return(std::vector<SemanticReachNode>{ret_node}));
    EXPECT_CALL(*inner_layer, process_all(time_step, SizeIs(1), false))
        .WillOnce(Return(std::vector<SemanticReachNode>{ret_node2}));

    auto grouped = make_grouped();

    auto nodes = std::vector<SemanticReachNode>{node, node2, node3};
    auto result = grouped.process_all(time_step, nodes, false);
    auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
    EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{2}, std::unordered_set<size_t>{2}));
}

TEST_F(GroupedTest, InitializeAll) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{1}}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{1}}};
    auto node3 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}, {{0}}, {{2}}};

    EXPECT_CALL(*inner_layer, process_all(time_step, SizeIs(2), true))
        .WillOnce(Return(std::vector<SemanticReachNode>{}));
    EXPECT_CALL(*inner_layer, process_all(time_step, SizeIs(1), true))
        .WillOnce(Return(std::vector<SemanticReachNode>{}));

    auto grouped = make_grouped();

    auto nodes = std::vector<SemanticReachNode>{node, node2, node3};
    auto result = grouped.process_all(time_step, nodes, true);
    EXPECT_TRUE(result.empty());
}
