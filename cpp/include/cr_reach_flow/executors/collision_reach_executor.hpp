#pragma once

#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::executors {
class CollisionReachExecutor : public ReachExecutor<reach_flow::nodes::CollisionReachNode> {
  private:
    static std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::CollisionReachNode>>
    create_processing_layer(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                            const collision::CollisionCheckerPtr &collision_checker);

  public:
    CollisionReachExecutor(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                           const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty);

    CollisionReachExecutor(double dt, const reach_flow::layers::propagation::PointMassParameters &point_mass_params,
                           const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                           const geometry::CurvilinearCoordinateSystemPtr &ccs);
};
} // namespace reach_flow::executors
