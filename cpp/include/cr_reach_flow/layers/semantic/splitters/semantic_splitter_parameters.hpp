#pragma once

#include "cr_reach_flow/model_checking/predicates/predicate_config.hpp"

#include <unordered_set>

namespace reach_flow::layers::semantic::splitters {
struct SemanticSplitterParameters {
    double minimum_region_area{0.01};
    double lanelet_inflation_radius{0.8};

    reach_flow::model_checking::predicates::PredicateConfiguration predicate_config;
};
} // namespace reach_flow::layers::semantic::splitters
