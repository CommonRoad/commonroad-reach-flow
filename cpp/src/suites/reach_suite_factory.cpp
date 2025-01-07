#include "cr_reach_flow/suites/reach_suite_factory.hpp"

#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"
#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/layers/meta/grouped.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splitter.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/post_processors/meta/sequential.hpp"
#include "cr_reach_flow/post_processors/pruning/dangling_node_pruner.hpp"
#include "cr_reach_flow/post_processors/pruning/semantic_final_state_pruner.hpp"

using namespace reach_flow::suites;

using reach_flow::initializers::base_set::CartesianUncertaintyInitializer;
using reach_flow::initializers::base_set::CurvilinearUncertaintyInitializer;
using reach_flow::layers::Layer;
using reach_flow::layers::collision::CollisionFilter;
using reach_flow::layers::meta::Grouped;
using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::propagation::PointMassPropagator;
using reach_flow::layers::repartition::PositionRepartitioner;
using reach_flow::layers::semantic::SemanticSplitter;
using reach_flow::layers::semantic::splitters::SemanticSplitterParameters;
using reach_flow::model_checking::FiniteAutomaton;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::post_processors::PostProcessor;
using reach_flow::post_processors::pruning::DanglingNodePruner;
using reach_flow::post_processors::pruning::SemanticFinalStatePruner;

ReachSuite<CollisionReachNode>
ReachSuiteFactory::make_cartesian_collision_reach_suite(double dt, const PointMassParameters &point_mass_params,
                                                        const collision::CollisionCheckerPtr &collision_checker,
                                                        double initial_uncertainty) {
    return {std::make_unique<CartesianUncertaintyInitializer<CollisionReachNode>>(initial_uncertainty),
            make_collision_processing_layer(dt, point_mass_params, collision_checker),
            std::make_unique<DanglingNodePruner<CollisionReachNode>>()};
}
ReachSuite<CollisionReachNode> ReachSuiteFactory::make_collision_reach_suite(
    double dt, const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
    double initial_uncertainty, const geometry::CurvilinearCoordinateSystemPtr &ccs) {
    return {std::make_unique<CurvilinearUncertaintyInitializer<CollisionReachNode>>(ccs, initial_uncertainty),
            make_collision_processing_layer(dt, point_mass_params, collision_checker),
            std::make_unique<DanglingNodePruner<CollisionReachNode>>()};
}
ReachSuite<SemanticReachNode> ReachSuiteFactory::make_semantic_reach_suite(
    double dt, const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
    const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
    const std::shared_ptr<FiniteAutomaton> &automaton, const std::shared_ptr<World> &world,
    const geometry::CurvilinearCoordinateSystemPtr &ccs) {
    return {std::make_unique<CurvilinearUncertaintyInitializer<SemanticReachNode>>(ccs, initial_uncertainty),
            make_semantic_processing_layer(dt, point_mass_params, splitter_params, collision_checker, automaton, world,
                                           ccs),
            make_semantic_post_processor(automaton)};
}

ReachSuite<reach_flow::nodes::SemanticReachNode> ReachSuiteFactory::make_semantic_reach_suite(
    double dt, const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
    const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
    const std::vector<std::string> &ltlf_specifications, const std::shared_ptr<World> &world,
    const geometry::CurvilinearCoordinateSystemPtr &ccs) {
    return make_semantic_reach_suite(dt, point_mass_params, splitter_params, collision_checker, initial_uncertainty,
                                     std::make_shared<FiniteAutomaton>(ltlf_specifications), world, ccs);
}

std::unique_ptr<Layer<CollisionReachNode>>
ReachSuiteFactory::make_collision_processing_layer(double dt, const PointMassParameters &point_mass_params,
                                                   const collision::CollisionCheckerPtr &collision_checker) {
    auto layers = std::vector<std::shared_ptr<Layer<CollisionReachNode>>>{};
    layers.emplace_back(std::make_unique<PointMassPropagator<CollisionReachNode>>(dt, point_mass_params));
    layers.emplace_back(std::make_unique<CollisionFilter<CollisionReachNode>>(collision_checker));
    layers.emplace_back(std::make_unique<PositionRepartitioner<CollisionReachNode>>());
    return std::make_unique<layers::meta::Sequential<CollisionReachNode>>(std::move(layers));
}

std::unique_ptr<Layer<SemanticReachNode>> ReachSuiteFactory::make_semantic_processing_layer(
    double dt, const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
    const collision::CollisionCheckerPtr &collision_checker, const std::shared_ptr<FiniteAutomaton> &automaton,
    const std::shared_ptr<World> &world, const geometry::CurvilinearCoordinateSystemPtr &ccs) {
    auto layers = std::vector<std::shared_ptr<layers::Layer<SemanticReachNode>>>{};
    layers.emplace_back(std::make_unique<PointMassPropagator<SemanticReachNode>>(dt, point_mass_params));
    layers.emplace_back(std::make_unique<SemanticSplitter<SemanticReachNode>>(automaton, world, ccs, splitter_params));
    layers.emplace_back(std::make_unique<CollisionFilter<SemanticReachNode>>(collision_checker));
    layers.emplace_back(
        std::make_unique<Grouped<SemanticReachNode, 0>>(std::make_unique<PositionRepartitioner<SemanticReachNode>>()));
    return std::make_unique<layers::meta::Sequential<SemanticReachNode>>(std::move(layers));
}

std::unique_ptr<PostProcessor<SemanticReachNode>>
ReachSuiteFactory::make_semantic_post_processor(const std::shared_ptr<FiniteAutomaton> &automaton) {
    auto post_processors = std::vector<std::shared_ptr<PostProcessor<SemanticReachNode>>>{};
    post_processors.emplace_back(std::make_unique<SemanticFinalStatePruner<SemanticReachNode>>(automaton));
    post_processors.emplace_back(std::make_unique<DanglingNodePruner<SemanticReachNode>>());
    return std::make_unique<post_processors::meta::Sequential<SemanticReachNode>>(std::move(post_processors));
}
