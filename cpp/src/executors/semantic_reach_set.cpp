#include "cr_reach_flow/executors/semantic_reach_set.hpp"

#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"

using namespace reach_flow;
using namespace reach_flow::executors;

SemanticReachSet::SemanticReachSet(double dt, layers::propagation::PointMassParameters const &point_mass_params)
    : ReachSet(create_processing_layer(dt, point_mass_params)) {}

std::unique_ptr<layers::Layer<nodes::SemanticReachNode>> executors::SemanticReachSet::create_processing_layer(
    double dt, layers::propagation::PointMassParameters const &point_mass_params) {
    auto layers = std::vector<std::unique_ptr<layers::Layer<nodes::SemanticReachNode>>>{};
    layers.emplace_back(
        std::make_unique<layers::propagation::PointMassPropagator<nodes::SemanticReachNode>>(dt, point_mass_params));
    layers.emplace_back(std::make_unique<layers::collision::CollisionFilter<nodes::SemanticReachNode>>());
    return std::make_unique<layers::meta::Sequential<nodes::SemanticReachNode>>(std::move(layers));
}
