#include "test_breadth_first_frontier.hpp"

TEST_F(BreadthFirstFrontierTest, Add) {
    EXPECT_EQ(breadth_first_frontier.size(), 0);

    breadth_first_frontier.add(time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13});
    EXPECT_EQ(breadth_first_frontier.size(), 1);

    // We can add new nodes for the same time step
    breadth_first_frontier.add(time_step, {trackers.tracker2, trackers.tracker3});
    EXPECT_EQ(breadth_first_frontier.size(), 3);

    // But adding nodes for a different time step should throw an error and keep the frontier intact
    EXPECT_THROW(breadth_first_frontier.add(time_step + 1, {trackers.tracker2, trackers.tracker3}), std::runtime_error);
    EXPECT_EQ(breadth_first_frontier.size(), 3);
}

TEST_F(BreadthFirstFrontierTest, PopNextNodesSuccess) {
    breadth_first_frontier.add(
        time_step, {trackers.tracker11, trackers.tracker12, trackers.tracker13, trackers.tracker2, trackers.tracker3});
    ASSERT_EQ(breadth_first_frontier.size(), 3);

    const auto popped = breadth_first_frontier.pop_next_nodes(time_step, time_step + 2);
    EXPECT_TRUE(popped.has_value());
    EXPECT_EQ(popped->first, time_step);
    EXPECT_EQ(popped->second.size(), 5);
    // Popping removes the nodes from the frontier
    EXPECT_EQ(breadth_first_frontier.size(), 0);
}

TEST_F(BreadthFirstFrontierTest, PopNextNodesEmpty) {
    const auto popped = breadth_first_frontier.pop_next_nodes(time_step, time_step + 2);
    EXPECT_FALSE(popped.has_value());
}

TEST_F(BreadthFirstFrontierTest, PopNextNodesNotInTimeInterval) {
    breadth_first_frontier.add(time_step + 3, {trackers.tracker11, trackers.tracker12, trackers.tracker13,
                                               trackers.tracker2, trackers.tracker3});
    const auto popped = breadth_first_frontier.pop_next_nodes(time_step, time_step + 2);
    // The nodes are not popped since they are not in the specified time interval
    EXPECT_FALSE(popped.has_value());
    EXPECT_EQ(breadth_first_frontier.size(), 3);
}
