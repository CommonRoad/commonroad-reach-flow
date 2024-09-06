#pragma once

#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splitter.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/suites/reach_suite.hpp"

#include <collision/collision_checker.h>
#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::suites {
class ReachSuiteFactory {
  private:
    static std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::CollisionReachNode>>
    make_collision_processing_layer(double dt,
                                    const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                                    const collision::CollisionCheckerPtr &collision_checker);

    static std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>>
    make_semantic_processing_layer(double dt,
                                   const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                                   const reach_flow::layers::semantic::SemanticSplitterParameters &splitter_params,
                                   const collision::CollisionCheckerPtr &collision_checker,
                                   const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
                                   const std::shared_ptr<World> &world,
                                   const geometry::CurvilinearCoordinateSystemPtr &ccs);

    static std::unique_ptr<reach_flow::post_processors::PostProcessor<reach_flow::nodes::SemanticReachNode>>
    make_semantic_post_processor(const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton);

  public:
    ReachSuiteFactory() = delete;

    static ReachSuite<reach_flow::nodes::CollisionReachNode> make_cartesian_collision_reach_suite(
        double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
        const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty);

    static ReachSuite<reach_flow::nodes::CollisionReachNode>
    make_collision_reach_suite(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                               const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                               const geometry::CurvilinearCoordinateSystemPtr &ccs);

    static ReachSuite<reach_flow::nodes::SemanticReachNode>
    make_semantic_reach_suite(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                              const reach_flow::layers::semantic::SemanticSplitterParameters &splitter_params,
                              const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                              const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
                              const std::shared_ptr<World> &world, const geometry::CurvilinearCoordinateSystemPtr &ccs);

    static ReachSuite<reach_flow::nodes::SemanticReachNode>
    make_semantic_reach_suite(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                              const reach_flow::layers::semantic::SemanticSplitterParameters &splitter_params,
                              const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                              const std::vector<std::string> &ltlf_specifications, const std::shared_ptr<World> &world,
                              const geometry::CurvilinearCoordinateSystemPtr &ccs);
};
} // namespace reach_flow::suites
