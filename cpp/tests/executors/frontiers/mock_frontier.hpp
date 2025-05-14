#pragma once

#include "cr_reach_flow/executors/frontiers/frontier.hpp"

#include <gmock/gmock.h>

template <typename T> class MockFrontier : public reach_flow::executors::frontiers::Frontier<T> {
  public:
    MOCK_METHOD(size_t, size, (), (override));
    MOCK_METHOD(void, add, (int time_step, std::vector<reach_flow::executors::ReachNodeTracker<T>> nodes), (override));
    MOCK_METHOD((std::optional<std::pair<int, std::vector<reach_flow::executors::ReachNodeTracker<T>>>>),
                pop_next_nodes, (int start, int end), (override));
};
