#include "test_sequential.hpp"

#include "cr_reach_flow/layers/meta/sequential.hpp"

#include <ranges>

using reach_flow::nodes::SemanticReachNode;
using testing::InSequence;
using testing::Return;
using testing::UnorderedElementsAre;

SequentialTest::SequentialTest()
    : layer1(std::make_unique<MockLayer<SemanticReachNode>>()),
      layer2(std::make_unique<MockLayer<SemanticReachNode>>()),
      layer3(std::make_unique<MockLayer<SemanticReachNode>>()) {}

reach_flow::layers::meta::Sequential<reach_flow::nodes::SemanticReachNode> SequentialTest::make_sequential() {
    auto layers = std::vector<std::shared_ptr<reach_flow::layers::Layer<SemanticReachNode>>>{};
    layers.emplace_back(std::move(layer1));
    layers.emplace_back(std::move(layer2));
    layers.emplace_back(std::move(layer3));

    return reach_flow::layers::meta::Sequential<SemanticReachNode>(std::move(layers));
}

TEST_F(SequentialTest, Process) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}};

    InSequence seq;
    EXPECT_CALL(*layer1, process(time_step, testing::_, false)).WillOnce(Return(std::vector<SemanticReachNode>{node}));
    EXPECT_CALL(*layer2, process(time_step, testing::_, false))
        .WillOnce(Return(std::vector<SemanticReachNode>{node, node2}));
    EXPECT_CALL(*layer3, process(time_step, testing::_, false))
        .Times(2)
        .WillOnce(Return(std::vector<SemanticReachNode>{node}))
        .WillOnce(Return(std::vector<SemanticReachNode>{node2}));

    auto sequential = make_sequential();

    auto result = sequential.process(time_step, node, false);
    auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
    EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{1}, std::unordered_set<size_t>{2}));
}

TEST_F(SequentialTest, Initialize) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}};

    InSequence seq;
    EXPECT_CALL(*layer1, process(time_step, testing::_, true)).WillOnce(Return(std::vector<SemanticReachNode>{node}));
    EXPECT_CALL(*layer2, process(time_step, testing::_, true)).WillOnce(Return(std::vector<SemanticReachNode>{}));
    EXPECT_CALL(*layer3, process(testing::_, testing::_, testing::_)).Times(0);

    auto sequential = make_sequential();

    auto result = sequential.process(time_step, node, true);
    EXPECT_TRUE(result.empty());
}

TEST_F(SequentialTest, ProcessAll) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}};
    auto node3 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {3}};

    InSequence seq;
    EXPECT_CALL(*layer1, process_all(time_step, testing::_, false))
        .WillOnce(Return(std::vector<SemanticReachNode>{node3}));
    EXPECT_CALL(*layer2, process_all(time_step, testing::_, false))
        .WillOnce(Return(std::vector<SemanticReachNode>{node, node2}));
    EXPECT_CALL(*layer3, process_all(time_step, testing::_, false))
        .WillOnce(Return(std::vector<SemanticReachNode>{node, node2, node3}));

    auto sequential = make_sequential();

    auto nodes = std::vector<SemanticReachNode>{node, node2};
    auto result = sequential.process_all(time_step, nodes, false);
    auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
    EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{1}, std::unordered_set<size_t>{2},
                                              std::unordered_set<size_t>{3}));
}

TEST_F(SequentialTest, InitializeAll) {
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}};
    auto node3 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {3}};

    InSequence seq;
    EXPECT_CALL(*layer1, process_all(time_step, testing::_, true))
        .WillOnce(Return(std::vector<SemanticReachNode>{node3}));
    EXPECT_CALL(*layer2, process_all(time_step, testing::_, true)).WillOnce(Return(std::vector<SemanticReachNode>{}));
    EXPECT_CALL(*layer3, process_all(testing::_, testing::_, testing::_)).Times(0);

    auto sequential = make_sequential();

    auto nodes = std::vector<SemanticReachNode>{node, node2};
    auto result = sequential.process_all(time_step, nodes, true);
    EXPECT_TRUE(result.empty());
}
