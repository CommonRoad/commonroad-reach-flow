#pragma once

#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <algorithm>
#include <ranges>
#include <unordered_map>
#include <utility>
#include <vector>

namespace reach_flow::executors {
class ReachSet {
  private:
    using BaseSet = reach_flow::sets::BaseSet;
    using BaseSetVector = std::vector<std::shared_ptr<BaseSet>>;

    std::unique_ptr<reach_flow::layers::Layer<BaseSet>> layer;

    std::unordered_map<int, BaseSetVector> sets_over_time;

  public:
    explicit ReachSet(std::unique_ptr<reach_flow::layers::Layer<BaseSet>> processing_layer);

    inline void set_reachable_sets(int time_step, BaseSetVector sets) {
        sets_over_time.emplace(time_step, std::move(sets));
    }

    inline const BaseSetVector &get_reachable_sets(int time_step) const { return sets_over_time.at(time_step); }

    void compute(int time_step);

    void compute(int from, int to);
};
} // namespace reach_flow::executors
