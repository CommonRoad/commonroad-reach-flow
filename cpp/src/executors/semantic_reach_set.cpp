#include <utility>

#include "cr_reach_flow/executors/semantic_reach_set.hpp"

#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"

using namespace reach_flow;
using namespace reach_flow::executors;

SemanticReachSet::SemanticReachSet(double dt, const layers::propagation::PointMassParameters &point_mass_params,
                                   const collision::CollisionCheckerPtr &collisionChecker)
    : ReachSet(create_processing_layer(dt, point_mass_params, collisionChecker)) {}

std::unique_ptr<layers::Layer<nodes::SemanticReachNode>>
executors::SemanticReachSet::create_processing_layer(double dt,
                                                     const layers::propagation::PointMassParameters &point_mass_params,
                                                     const collision::CollisionCheckerPtr &collisionChecker) {
    auto layers = std::vector<std::unique_ptr<layers::Layer<nodes::SemanticReachNode>>>{};
    layers.emplace_back(
        std::make_unique<layers::propagation::PointMassPropagator<nodes::SemanticReachNode>>(dt, point_mass_params));
    layers.emplace_back(
        std::make_unique<layers::collision::CollisionFilter<nodes::SemanticReachNode>>(collisionChecker));
    layers.emplace_back(std::make_unique<layers::repartition::PositionRepartitioner<nodes::SemanticReachNode>>());
    return std::make_unique<layers::meta::Sequential<nodes::SemanticReachNode>>(std::move(layers));
}
