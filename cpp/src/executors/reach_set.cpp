#include "cr_reach_flow/executors/reach_set.hpp"

using namespace reach_flow::executors;

ReachSet::ReachSet(std::unique_ptr<reach_flow::layers::Layer<BaseSet>> processing_layer)
    : layer(std::move(processing_layer)) {}

void ReachSet::compute(int time_step) {
    using namespace std::ranges::views;

    if (sets_over_time.find(time_step - 1) == sets_over_time.end()) {
        throw std::invalid_argument("Reachable sets for the previous time step (" + std::to_string(time_step - 1) +
                                    ") are not computed yet.");
    }

    const auto &previous_sets = sets_over_time.at(time_step - 1);

    // Deep copy of the previous sets
    auto new_sets = std::vector<BaseSet>{};
    new_sets.reserve(previous_sets.size());
    for (auto &set : previous_sets) {
        new_sets.push_back(*set);
    }

    sets_over_time[time_step].clear(); // Overwrite previously computed sets, if any
    std::ranges::move(new_sets | transform([this](auto &set) { return layer->process(set); }) | join |
                          transform([](const auto &set) { return std::make_shared<BaseSet>(set); }),
                      std::back_inserter(sets_over_time[time_step]));
}

void ReachSet::compute(int from, int to) {
    for (int i = from; i <= to; ++i) {
        compute(i);
    }
}
