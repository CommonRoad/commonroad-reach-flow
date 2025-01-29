#include "test_sequential.hpp"

#include "cr_reach_flow/reach_graph/reach_graph.hpp"

using reach_flow::nodes::SemanticReachNode;
using reach_flow::reach_graph::ReachGraph;
using testing::InSequence;
using testing::Return;
using testing::UnorderedElementsAre;

SequentialPostProcessorTest::SequentialPostProcessorTest()
    : pp1(std::make_unique<MockPostProcessor<SemanticReachNode>>()),
      pp2(std::make_unique<MockPostProcessor<SemanticReachNode>>()),
      pp3(std::make_unique<MockPostProcessor<SemanticReachNode>>()) {}

reach_flow::post_processors::meta::Sequential<reach_flow::nodes::SemanticReachNode>
SequentialPostProcessorTest::make_sequential() {
    auto post_processors =
        std::vector<std::shared_ptr<reach_flow::post_processors::PostProcessor<SemanticReachNode>>>{};
    post_processors.emplace_back(std::move(pp1));
    post_processors.emplace_back(std::move(pp2));
    post_processors.emplace_back(std::move(pp3));

    return reach_flow::post_processors::meta::Sequential<SemanticReachNode>(std::move(post_processors));
}

TEST_F(SequentialPostProcessorTest, Process) {
    auto reach_graph = ReachGraph<SemanticReachNode>::from_reach_nodes({});

    InSequence seq;
    EXPECT_CALL(*pp1, process(testing::_));
    EXPECT_CALL(*pp2, process(testing::_));
    EXPECT_CALL(*pp3, process(testing::_));

    auto sequential = make_sequential();

    sequential.process(reach_graph);
}
