#pragma once

#include "cr_reach_flow/model_checking/predicates/predicate_config.hpp"

#include <unordered_set>

namespace reach_flow::layers::semantic::splitters {
struct SemanticSplitterParameters {
    double minimum_region_area{0.01};
    double lanelet_inflation_radius{0.8};

    reach_flow::model_checking::predicates::PredicateConfiguration predicate_config;

    std::unordered_set<size_t> route_lanelet_ids;
};
} // namespace reach_flow::layers::semantic::splitters
