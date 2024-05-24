#include "cr_reach_flow/executors/semantic_reach_executor.hpp"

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

#include <utility>

using namespace reach_flow::executors;

using reach_flow::initializers::base_set::CurvilinearUncertaintyInitializer;
using reach_flow::layers::Layer;
using reach_flow::layers::collision::CollisionFilter;
using reach_flow::layers::meta::Grouped;
using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::propagation::PointMassPropagator;
using reach_flow::layers::repartition::PositionRepartitioner;
using reach_flow::layers::semantic::SemanticSplitter;
using reach_flow::model_checking::FiniteAutomaton;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::post_processors::PostProcessor;
using reach_flow::post_processors::pruning::DanglingNodePruner;
using reach_flow::post_processors::pruning::SemanticFinalStatePruner;

SemanticReachExecutor::SemanticReachExecutor(
    double dt, const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
    double initial_uncertainty, const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
    const std::shared_ptr<World> &world, const geometry::CurvilinearCoordinateSystemPtr &ccs)
    : ReachExecutor(std::make_unique<CurvilinearUncertaintyInitializer<SemanticReachNode>>(ccs, initial_uncertainty),
                    create_processing_layer(dt, point_mass_params, collision_checker, automaton, world, ccs),
                    create_post_processor(automaton)) {}

SemanticReachExecutor::SemanticReachExecutor(double dt, const PointMassParameters &point_mass_params,
                                             const collision::CollisionCheckerPtr &collision_checker,
                                             double initial_uncertainty,
                                             const std::vector<std::string> &ltlf_specifications,
                                             const std::shared_ptr<World> &world,
                                             const geometry::CurvilinearCoordinateSystemPtr &ccs)
    : SemanticReachExecutor(dt, point_mass_params, collision_checker, initial_uncertainty,
                            std::make_shared<FiniteAutomaton>(ltlf_specifications), world, ccs) {}

std::unique_ptr<Layer<SemanticReachNode>> SemanticReachExecutor::create_processing_layer(
    double dt, const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
    const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton, const std::shared_ptr<World> &world,
    const geometry::CurvilinearCoordinateSystemPtr &ccs) {
    auto layers = std::vector<std::shared_ptr<layers::Layer<SemanticReachNode>>>{};
    layers.emplace_back(std::make_unique<PointMassPropagator<SemanticReachNode>>(dt, point_mass_params));
    layers.emplace_back(std::make_unique<SemanticSplitter<SemanticReachNode>>(automaton, world, ccs));
    layers.emplace_back(std::make_unique<CollisionFilter<SemanticReachNode>>(collision_checker));
    layers.emplace_back(
        std::make_unique<Grouped<SemanticReachNode, 0>>(std::make_unique<PositionRepartitioner<SemanticReachNode>>()));
    return std::make_unique<layers::meta::Sequential<SemanticReachNode>>(std::move(layers));
}

std::unique_ptr<PostProcessor<SemanticReachNode>> SemanticReachExecutor::create_post_processor(
    const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton) {
    auto post_processors = std::vector<std::shared_ptr<PostProcessor<SemanticReachNode>>>{};
    post_processors.emplace_back(std::make_unique<SemanticFinalStatePruner<SemanticReachNode>>(automaton));
    post_processors.emplace_back(std::make_unique<DanglingNodePruner<SemanticReachNode>>());
    return std::make_unique<post_processors::meta::Sequential<SemanticReachNode>>(std::move(post_processors));
}
