#include "cr_reach_flow/executors/collision_reach_executor.hpp"

#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"
#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"
#include "cr_reach_flow/post_processors/pruning/dangling_node_pruner.hpp"

#include <utility>

using namespace reach_flow::executors;

using reach_flow::initializers::base_set::CartesianUncertaintyInitializer;
using reach_flow::initializers::base_set::CurvilinearUncertaintyInitializer;
using reach_flow::layers::Layer;
using reach_flow::layers::collision::CollisionFilter;
using reach_flow::layers::meta::Sequential;
using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::propagation::PointMassPropagator;
using reach_flow::layers::repartition::PositionRepartitioner;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::post_processors::pruning::DanglingNodePruner;

CollisionReachExecutor::CollisionReachExecutor(double dt, const PointMassParameters &point_mass_params,
                                               const collision::CollisionCheckerPtr &collision_checker,
                                               double initial_uncertainty)
    : ReachExecutor(std::make_unique<CartesianUncertaintyInitializer<CollisionReachNode>>(initial_uncertainty),
                    create_processing_layer(dt, point_mass_params, collision_checker),
                    std::make_unique<DanglingNodePruner<CollisionReachNode>>()) {}

CollisionReachExecutor::CollisionReachExecutor(double dt, const PointMassParameters &point_mass_params,
                                               const collision::CollisionCheckerPtr &collision_checker,
                                               double initial_uncertainty,
                                               const geometry::CurvilinearCoordinateSystemPtr &ccs)
    : ReachExecutor(std::make_unique<CurvilinearUncertaintyInitializer<CollisionReachNode>>(ccs, initial_uncertainty),
                    create_processing_layer(dt, point_mass_params, collision_checker),
                    std::make_unique<DanglingNodePruner<CollisionReachNode>>()) {}

std::unique_ptr<Layer<CollisionReachNode>>
CollisionReachExecutor::create_processing_layer(double dt,
                                                const layers::propagation::PointMassParameters &point_mass_params,
                                                const collision::CollisionCheckerPtr &collision_checker) {
    auto layers = std::vector<std::shared_ptr<layers::Layer<CollisionReachNode>>>{};
    layers.emplace_back(std::make_unique<PointMassPropagator<CollisionReachNode>>(dt, point_mass_params));
    layers.emplace_back(std::make_unique<CollisionFilter<CollisionReachNode>>(collision_checker));
    layers.emplace_back(std::make_unique<PositionRepartitioner<CollisionReachNode>>());
    return std::make_unique<Sequential<CollisionReachNode>>(std::move(layers));
}
