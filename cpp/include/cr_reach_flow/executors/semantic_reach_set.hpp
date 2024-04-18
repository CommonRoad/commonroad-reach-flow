#pragma once

#include "cr_reach_flow/executors/reach_set.hpp"
#include "cr_reach_flow/layers/layer.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

namespace reach_flow::executors {
class SemanticReachSet : public ReachSet {
  private:
    static std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>>
    create_processing_layer(double dt, reach_flow::layers::propagation::PointMassParameters const &point_mass_params);

  public:
    SemanticReachSet(double dt, reach_flow::layers::propagation::PointMassParameters const &point_mass_params);
};
} // namespace reach_flow::executors
