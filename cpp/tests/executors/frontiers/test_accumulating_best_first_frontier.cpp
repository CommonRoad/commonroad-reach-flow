#include "test_accumulating_best_first_frontier.hpp"

using testing::Return;
using testing::UnorderedPointwise;

MATCHER(DrivableArea, "") {
    auto node = std::get<0>(arg);
    auto base_set = std::get<1>(arg);
    return node->get_set().position_rectangle() == base_set.position_rectangle();
}

AccumulatingBestFirstFrontierTest::AccumulatingBestFirstFrontierTest()
    : accumulating_best_first_frontier(cost_function_double),
      accumulating_best_first_frontier_with_heuristic(cost_function_double, heuristic),
      accumulating_best_first_frontier_with_non_accumulating(cost_function_int, cost_function_double) {
    ON_CALL(*cost_function_double, compute_cost(testing::_, testing::_)).WillByDefault(Return(100.0));
    ON_CALL(*cost_function_int, compute_cost(testing::_, testing::_)).WillByDefault(Return(100));
    ON_CALL(*heuristic, compute_cost(testing::_, testing::_)).WillByDefault(Return(100.0));
}

TEST_F(AccumulatingBestFirstFrontierTest, Add) {
    EXPECT_EQ(accumulating_best_first_frontier.size(), 0);

    // Add three nodes belonging to the same connected component
    accumulating_best_first_frontier.add(time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(accumulating_best_first_frontier.size(), 1);

    // We can add new nodes for the same time step ...
    accumulating_best_first_frontier.add(time_step, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(accumulating_best_first_frontier.size(), 3);

    // ... or for a different time step
    accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(accumulating_best_first_frontier.size(), 5);
}

TEST_F(AccumulatingBestFirstFrontierTest, AddHeuristic) {
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 0);

    // Add three nodes belonging to the same connected component
    accumulating_best_first_frontier_with_heuristic.add(time_step,
                                                        {trackers.tracker11, trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 1);

    // We can add new nodes for the same time step ...
    accumulating_best_first_frontier_with_heuristic.add(time_step, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 3);

    // ... or for a different time step
    accumulating_best_first_frontier_with_heuristic.add(time_step + 1, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 5);
}

TEST_F(AccumulatingBestFirstFrontierTest, AddNonAccumulating) {
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 0);

    // Add three nodes belonging to the same connected component
    accumulating_best_first_frontier_with_non_accumulating.add(
        time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 1);

    // We can add new nodes for the same time step ...
    accumulating_best_first_frontier_with_non_accumulating.add(time_step, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 3);

    // ... or for a different time step
    accumulating_best_first_frontier_with_non_accumulating.add(time_step + 1, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 5);
}

TEST_F(AccumulatingBestFirstFrontierTest, AddConnecting) {
    EXPECT_EQ(accumulating_best_first_frontier.size(), 0);

    // Add two nodes forming separate connected components ...
    accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(accumulating_best_first_frontier.size(), 2);

    // ... and now add the node that connects them
    accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker11});
    EXPECT_EQ(accumulating_best_first_frontier.size(), 1);
}

TEST_F(AccumulatingBestFirstFrontierTest, AddConnectingHeuristic) {
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 0);

    // Add two nodes forming separate connected components ...
    accumulating_best_first_frontier_with_heuristic.add(time_step + 1, {trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 2);

    // ... and now add the node that connects them
    accumulating_best_first_frontier_with_heuristic.add(time_step + 1, {trackers.tracker11});
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 1);
}

TEST_F(AccumulatingBestFirstFrontierTest, AddConnectingNonAccumulating) {
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 0);

    // Add two nodes forming separate connected components ...
    accumulating_best_first_frontier_with_non_accumulating.add(time_step + 1, {trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 2);

    // ... and now add the node that connects them
    accumulating_best_first_frontier_with_non_accumulating.add(time_step + 1, {trackers.tracker11});
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 1);
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesSuccess) {
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(),
                                                {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}),
                             time_step))
        .WillOnce(Return(5.0));
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), time_step))
        .WillOnce(Return(6.0));
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .WillOnce(Return(2.0));

    // Add the first batch of trackers
    accumulating_best_first_frontier.add(
        time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13, trackers.tracker2});
    ASSERT_EQ(accumulating_best_first_frontier.size(), 2);

    // Pop the best connected component
    {
        const auto popped = accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step);
        EXPECT_EQ(popped->second.size(), 3);
        EXPECT_EQ(accumulating_best_first_frontier.size(), 1);
    }

    // Pretend that we computed the successors of the popped nodes and add the new trackers
    accumulating_best_first_frontier.add(time_step + 1, {trackers.tracker3});
    ASSERT_EQ(accumulating_best_first_frontier.size(), 2);

    // Pop the best connected component again, we expect the one from time_step, since its accumulated cost is lower
    // than that of the new one
    {
        const auto popped = accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step);
        EXPECT_EQ(popped->second.size(), 1);
        EXPECT_EQ(accumulating_best_first_frontier.size(), 1);
    }

    // Pop the last connected component
    {
        const auto popped = accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step + 1);
        EXPECT_EQ(popped->second.size(), 1);
        EXPECT_EQ(accumulating_best_first_frontier.size(), 0);
    }
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesSuccessHeuristic) {
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(),
                                                {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}),
                             time_step))
        .WillOnce(Return(6.0));
    EXPECT_CALL(*heuristic, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set11, base_sets.base_set12,
                                                                             base_sets.base_set13}),
                                         time_step))
        .WillOnce(Return(8.0));
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), time_step))
        .WillOnce(Return(5.0));
    EXPECT_CALL(*heuristic, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), time_step))
        .WillOnce(Return(10.0));
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .WillOnce(Return(3.0));
    EXPECT_CALL(*heuristic, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .WillOnce(Return(7.0));

    // Add the first batch of trackers
    accumulating_best_first_frontier_with_heuristic.add(
        time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13, trackers.tracker2});
    ASSERT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 2);

    // Pop the best connected component
    {
        const auto popped = accumulating_best_first_frontier_with_heuristic.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step);
        EXPECT_EQ(popped->second.size(), 3);
        EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 1);
    }

    // Pretend that we computed the successors of the popped nodes and add the new trackers
    accumulating_best_first_frontier_with_heuristic.add(time_step + 1, {trackers.tracker3});
    ASSERT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 2);

    // Pop the best connected component again, we expect the one from time_step, since its accumulated cost combined
    // with the heuristic is lower than that of the new one
    {
        const auto popped = accumulating_best_first_frontier_with_heuristic.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step);
        EXPECT_EQ(popped->second.size(), 1);
        EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 1);
    }

    // Pop the last connected component
    {
        const auto popped = accumulating_best_first_frontier_with_heuristic.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step + 1);
        EXPECT_EQ(popped->second.size(), 1);
        EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 0);
    }
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesSuccessNonAccumulating) {
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(),
                                                {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}),
                             time_step))
        .WillOnce(Return(5.0));
    EXPECT_CALL(*cost_function_int,
                compute_cost(UnorderedPointwise(DrivableArea(),
                                                {base_sets.base_set11, base_sets.base_set12, base_sets.base_set13}),
                             time_step))
        .WillOnce(Return(1));
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), time_step))
        .WillOnce(Return(6.0));
    EXPECT_CALL(*cost_function_int, compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set2}), time_step))
        .WillOnce(Return(1));
    // Cost function would return 3.0, but it should never be called due to lazy evaluation
    ON_CALL(*cost_function_double,
            compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .WillByDefault(Return(3.0));
    EXPECT_CALL(*cost_function_double,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .Times(0);
    EXPECT_CALL(*cost_function_int,
                compute_cost(UnorderedPointwise(DrivableArea(), {base_sets.base_set3}), time_step + 1))
        .WillOnce(Return(0));

    // Add the first batch of trackers
    accumulating_best_first_frontier_with_non_accumulating.add(
        time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13, trackers.tracker2});
    ASSERT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 2);

    // Pop the best connected component, non-accumulating cost matches, so we consider the accumulated cost
    {
        const auto popped =
            accumulating_best_first_frontier_with_non_accumulating.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step);
        EXPECT_EQ(popped->second.size(), 3);
        EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 1);
    }

    // Pretend that we computed the successors of the popped nodes and add the new trackers
    accumulating_best_first_frontier_with_non_accumulating.add(time_step + 1, {trackers.tracker3});
    ASSERT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 2);

    // Pop the best connected component again, we expect the one from time_step + 1, since its non-accumulating cost
    // is lower than that of the other one (non-accumulating cost takes precedence over accumulating cost)
    {
        const auto popped =
            accumulating_best_first_frontier_with_non_accumulating.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step + 1);
        EXPECT_EQ(popped->second.size(), 1);
        EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 1);
    }

    // Pop the last connected component
    {
        const auto popped =
            accumulating_best_first_frontier_with_non_accumulating.pop_next_nodes(time_step, time_step + 2);
        EXPECT_TRUE(popped.has_value());
        EXPECT_EQ(popped->first, time_step);
        EXPECT_EQ(popped->second.size(), 1);
        EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 0);
    }
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesEmpty) {
    const auto popped = accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
    EXPECT_FALSE(popped.has_value());
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesEmptyHeuristic) {
    const auto popped = accumulating_best_first_frontier_with_heuristic.pop_next_nodes(time_step, time_step + 2);
    EXPECT_FALSE(popped.has_value());
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesEmptyNonAccumulating) {
    const auto popped = accumulating_best_first_frontier_with_non_accumulating.pop_next_nodes(time_step, time_step + 2);
    EXPECT_FALSE(popped.has_value());
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesNotInTimeInterval) {
    accumulating_best_first_frontier.add(time_step + 3, {trackers.tracker11, trackers.tracker12, trackers.tracker13,
                                                         trackers.tracker2, trackers.tracker3});
    const auto popped = accumulating_best_first_frontier.pop_next_nodes(time_step, time_step + 2);
    // The nodes are not popped since they are not in the specified time interval
    EXPECT_FALSE(popped.has_value());
    EXPECT_EQ(accumulating_best_first_frontier.size(), 3);
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesNotInTimeIntervalHeuristic) {
    accumulating_best_first_frontier_with_heuristic.add(
        time_step + 3,
        {trackers.tracker11, trackers.tracker12, trackers.tracker13, trackers.tracker2, trackers.tracker3});
    const auto popped = accumulating_best_first_frontier_with_heuristic.pop_next_nodes(time_step, time_step + 2);
    // The nodes are not popped since they are not in the specified time interval
    EXPECT_FALSE(popped.has_value());
    EXPECT_EQ(accumulating_best_first_frontier_with_heuristic.size(), 3);
}

TEST_F(AccumulatingBestFirstFrontierTest, PopNextNodesNotInTimeIntervalNonAccumulating) {
    accumulating_best_first_frontier_with_non_accumulating.add(
        time_step + 3,
        {trackers.tracker11, trackers.tracker12, trackers.tracker13, trackers.tracker2, trackers.tracker3});
    const auto popped = accumulating_best_first_frontier_with_non_accumulating.pop_next_nodes(time_step, time_step + 2);
    // The nodes are not popped since they are not in the specified time interval
    EXPECT_FALSE(popped.has_value());
    EXPECT_EQ(accumulating_best_first_frontier_with_non_accumulating.size(), 3);
}
