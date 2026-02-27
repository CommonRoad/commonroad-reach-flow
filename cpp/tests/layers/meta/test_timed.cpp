#include "test_timed.hpp"

#include <ranges>
#include <thread>

using reach_flow::nodes::SemanticReachNode;
using testing::InSequence;
using testing::Return;
using testing::UnorderedElementsAre;

TimedLayerTest::TimedLayerTest() : inner_layer(std::make_unique<MockLayer<SemanticReachNode>>()) {}

namespace {
template <typename T> class Delay : public reach_flow::layers::Layer<T> {
  private:
    std::shared_ptr<reach_flow::layers::Layer<T>> inner_layer;

  public:
    explicit Delay(std::shared_ptr<reach_flow::layers::Layer<T>> inner_layer) : inner_layer(std::move(inner_layer)) {}

    std::vector<T> process(int time_step, T &node, bool initialize = false) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return inner_layer->process(time_step, node, initialize);
    }

    std::vector<T> process_all(int time_step, std::vector<T> &nodes, bool initialize = false) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return inner_layer->process_all(time_step, nodes, initialize);
    }
};
} // namespace

reach_flow::layers::meta::Timed<SemanticReachNode> TimedLayerTest::make_timed() {
    return reach_flow::layers::meta::Timed<SemanticReachNode>{
        std::make_shared<Delay<SemanticReachNode>>(std::move(inner_layer))};
}

TEST_F(TimedLayerTest, TimedProcessing) {
    constexpr double tolerance = 10e-5;
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}};

    InSequence seq;
    EXPECT_CALL(*inner_layer, process(time_step, testing::_, true)).WillOnce(Return(std::vector{node, node2}));
    EXPECT_CALL(*inner_layer, process(time_step, testing::_, false)).WillOnce(Return(std::vector{node}));

    auto timed = make_timed();
    EXPECT_EQ(timed.get_execution_time_us(), 0);
    EXPECT_NEAR(timed.get_execution_time_s(), 0, tolerance);

    {
        auto result = timed.process(time_step, node, true);
        auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
        std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
        EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{1}, std::unordered_set<size_t>{2}));
    }
    auto exec_1 = timed.get_execution_time_us();
    EXPECT_GT(exec_1, 0);
    EXPECT_NEAR(timed.get_execution_time_s(), static_cast<long double>(exec_1) / 1e6, tolerance);

    {
        auto result = timed.process(time_step, node, false);
        auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
        std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
        EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{1}));
    }
    auto exec_2 = timed.get_execution_time_us();
    EXPECT_GT(exec_2, exec_1);
    EXPECT_NEAR(timed.get_execution_time_s(), static_cast<long double>(exec_2) / 1e6, tolerance);

    timed.reset_execution_time();
    EXPECT_EQ(timed.get_execution_time_us(), 0);
    EXPECT_NEAR(timed.get_execution_time_s(), 0, tolerance);
}

TEST_F(TimedLayerTest, TimedBatchProcessing) {
    constexpr double tolerance = 10e-5;
    auto node = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {1}};
    auto node2 = SemanticReachNode{{{0, 0, 1, 1}, {0, 0, 1, 1}}, {2}};
    auto nodes = std::vector{node, node2};

    InSequence seq;
    EXPECT_CALL(*inner_layer, process_all(time_step, testing::_, true)).WillOnce(Return(std::vector{node, node2}));
    EXPECT_CALL(*inner_layer, process_all(time_step, testing::_, false)).WillOnce(Return(std::vector{node}));

    auto timed = make_timed();
    EXPECT_EQ(timed.get_execution_time_us(), 0);
    EXPECT_NEAR(timed.get_execution_time_s(), 0, tolerance);

    {
        auto result = timed.process_all(time_step, nodes, true);
        auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
        std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
        EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{1}, std::unordered_set<size_t>{2}));
    }
    auto exec_1 = timed.get_execution_time_us();
    EXPECT_GT(exec_1, 0);
    EXPECT_NEAR(timed.get_execution_time_s(), static_cast<long double>(exec_1) / 1e6, tolerance);

    {
        auto result = timed.process_all(time_step, nodes, false);
        auto _parents = result | std::views::transform([](auto &node) { return node.get_parent_ids(); });
        std::vector<std::unordered_set<size_t>> parents{_parents.begin(), _parents.end()};
        EXPECT_THAT(parents, UnorderedElementsAre(std::unordered_set<size_t>{1}));
    }
    auto exec_2 = timed.get_execution_time_us();
    EXPECT_GT(exec_2, exec_1);
    EXPECT_NEAR(timed.get_execution_time_s(), static_cast<long double>(exec_2) / 1e6, tolerance);

    timed.reset_execution_time();
    EXPECT_EQ(timed.get_execution_time_us(), 0);
    EXPECT_NEAR(timed.get_execution_time_s(), 0, tolerance);
}
