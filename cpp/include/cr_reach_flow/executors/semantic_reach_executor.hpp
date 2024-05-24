#pragma once

#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <collision/collision_checker.h>
#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::executors {
class SemanticReachExecutor : public ReachExecutor<reach_flow::nodes::SemanticReachNode> {
  private:
    SemanticReachExecutor(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                          const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                          const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
                          const std::shared_ptr<World> &world, const geometry::CurvilinearCoordinateSystemPtr &ccs);

    static std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>>
    create_processing_layer(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                            const collision::CollisionCheckerPtr &collision_checker,
                            const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
                            const std::shared_ptr<World> &world, const geometry::CurvilinearCoordinateSystemPtr &ccs);

    static std::unique_ptr<reach_flow::post_processors::PostProcessor<reach_flow::nodes::SemanticReachNode>>
    create_post_processor(const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton);

  public:
    SemanticReachExecutor(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                          const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                          const std::vector<std::string> &ltlf_specifications, const std::shared_ptr<World> &world,
                          const geometry::CurvilinearCoordinateSystemPtr &ccs);
};
} // namespace reach_flow::executors
