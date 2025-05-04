#include "test_non_accumulating_best_first_frontier.hpp"

using testing::Return;
using testing::UnorderedPointwise;

MATCHER(DrivableArea, "") {
    auto node = std::get<0>(arg);
    auto base_set = std::get<1>(arg);
    return node->get_set().position_rectangle() == base_set.position_rectangle();
}

NonAccumulatingBestFirstFrontierTest::NonAccumulatingBestFirstFrontierTest()
    : non_accumulating_best_first_frontier(cost_function) {
    ON_CALL(*cost_function, compute_cost(testing::_, testing::_)).WillByDefault(Return(100.0));
}

TEST_F(NonAccumulatingBestFirstFrontierTest, Add) {
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 0);

    // Add three nodes belonging to the same connected component
    non_accumulating_best_first_frontier.add(time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 1);

    // We can add new nodes for the same time step ...
    non_accumulating_best_first_frontier.add(time_step, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 3);

    // ... or for a different time step
    non_accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 5);
}

TEST_F(NonAccumulatingBestFirstFrontierTest, AddConnecting) {
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 0);

    // Add two nodes forming separate connected components ...
    non_accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 2);

    // ... and now add the node that connects them
    non_accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker11});
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 1);
}

TEST_F(NonAccumulatingBestFirstFrontierTest, PopNextNodesSuccess) {
    EXPECT_CALL(*cost_function,
                compute_cost(UnorderedPointwise(DrivableArea(),
                                                {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}),
                             time_step))
        .WillOnce(Return(1.0));
    EXPECT_CALL(*cost_function, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), time_step + 1))
        .WillOnce(Return(2.0));
    EXPECT_CALL(*cost_function, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .WillOnce(Return(3.0));
    non_accumulating_best_first_frontier.add(time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13});
    non_accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker2, trackers.tracker3});
    ASSERT_EQ(non_accumulating_best_first_frontier.size(), 3);

    const auto popped = non_accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
    EXPECT_TRUE(popped.has_value());
    EXPECT_EQ(popped->first, time_step);
    EXPECT_EQ(popped->second.size(), 3);
    // Popping removes the nodes from the frontier
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 2);
}

TEST_F(NonAccumulatingBestFirstFrontierTest, PopNextNodesEmpty) {
    const auto popped = non_accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
    EXPECT_FALSE(popped.has_value());
}

TEST_F(NonAccumulatingBestFirstFrontierTest, PopNextNodesNotInTimeInterval) {
    non_accumulating_best_first_frontier.add(time_step + 3, {trackers.tracker11, trackers.tracker12, trackers.tracker13,
                                                             trackers.tracker2, trackers.tracker3});
    const auto popped = non_accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
    // The nodes are not popped since they are not in the specified time interval
    EXPECT_FALSE(popped.has_value());
    EXPECT_EQ(non_accumulating_best_first_frontier.size(), 3);
}
