#include "cr_reach_flow/executors/semantic_reach_executor.hpp"

#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"
#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"

#include <utility>

using reach_flow::initializers::base_set::CartesianUncertaintyInitializer;
using reach_flow::initializers::base_set::CurvilinearUncertaintyInitializer;
using reach_flow::layers::Layer;
using reach_flow::nodes::SemanticReachNode;

using namespace reach_flow::executors;

SemanticReachExecutor::SemanticReachExecutor(double dt,
                                             const layers::propagation::PointMassParameters &point_mass_params,
                                             const collision::CollisionCheckerPtr &collisionChecker,
                                             double initial_uncertainty)
    : ReachExecutor(std::make_unique<CartesianUncertaintyInitializer<SemanticReachNode>>(initial_uncertainty),
                    create_processing_layer(dt, point_mass_params, collisionChecker)) {}

SemanticReachExecutor::SemanticReachExecutor(
    double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
    const collision::CollisionCheckerPtr &collisionChecker, double initial_uncertainty,
    const geometry::CurvilinearCoordinateSystemPtr &ccs)
    : ReachExecutor(std::make_unique<CurvilinearUncertaintyInitializer<SemanticReachNode>>(ccs, initial_uncertainty),
                    create_processing_layer(dt, point_mass_params, collisionChecker)) {}

std::unique_ptr<Layer<SemanticReachNode>>
SemanticReachExecutor::create_processing_layer(double dt,
                                               const layers::propagation::PointMassParameters &point_mass_params,
                                               const collision::CollisionCheckerPtr &collisionChecker) {
    auto layers = std::vector<std::shared_ptr<layers::Layer<nodes::SemanticReachNode>>>{};
    layers.emplace_back(
        std::make_unique<layers::propagation::PointMassPropagator<nodes::SemanticReachNode>>(dt, point_mass_params));
    layers.emplace_back(
        std::make_unique<layers::collision::CollisionFilter<nodes::SemanticReachNode>>(collisionChecker));
    layers.emplace_back(std::make_unique<layers::repartition::PositionRepartitioner<nodes::SemanticReachNode>>());
    return std::make_unique<layers::meta::Sequential<nodes::SemanticReachNode>>(std::move(layers));
}
