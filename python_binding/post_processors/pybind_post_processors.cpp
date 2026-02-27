#include "pybind_post_processors.hpp"

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/post_processors/center_to_rear_shifter.hpp"
#include "cr_reach_flow/post_processors/meta/sequential.hpp"
#include "cr_reach_flow/post_processors/post_processor.hpp"
#include "cr_reach_flow/post_processors/pruning/dangling_node_pruner.hpp"
#include "cr_reach_flow/post_processors/pruning/goal_region_pruner.hpp"
#include "cr_reach_flow/post_processors/pruning/semantic_final_state_pruner.hpp"

#include <commonroad_cpp/geometry/circle.h>

#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::post_processors;

using reach_flow::model_checking::FiniteAutomaton;
using reach_flow::nodes::DynamicReachNode;

void export_post_processors(nb::module_ &module) {
    auto post_processors = module.def_submodule("post_processors", "Classes representing post-processing steps.");

    nb::class_<PostProcessor<DynamicReachNode>>(post_processors, "PostProcessor")
        .def("process", &PostProcessor<DynamicReachNode>::process, "reach_graph"_a);

    nb::class_<CenterToRearShifter<DynamicReachNode>, PostProcessor<DynamicReachNode>>(post_processors,
                                                                                       "CenterToRearShifter")
        .def(nb::init<double>(), "rear_wheelbase"_a);

    export_meta_post_processors(post_processors);
    export_pruning(post_processors);
}

void export_meta_post_processors(nb::module_ &module) {
    const auto meta = module.def_submodule("meta", "Meta post-processors that combine other post-processors.");

    nb::class_<meta::Sequential<DynamicReachNode>, PostProcessor<DynamicReachNode>>(meta, "Sequential")
        .def(nb::init<std::vector<std::shared_ptr<PostProcessor<DynamicReachNode>>> &>(), "post_processors"_a);
}

void export_pruning(nb::module_ &module) {
    const auto pruning =
        module.def_submodule("pruning", "Post-processors that prune nodes from the reachability graph.");

    nb::class_<pruning::DanglingNodePruner<DynamicReachNode>, PostProcessor<DynamicReachNode>>(pruning,
                                                                                               "DanglingNodePruner")
        .def(nb::init<>());

    nb::class_<pruning::SemanticFinalStatePruner<DynamicReachNode>, PostProcessor<DynamicReachNode>>(
        pruning, "SemanticFinalStatePruner")
        .def(nb::init<std::shared_ptr<FiniteAutomaton>>(), "automaton"_a);

    nb::class_<pruning::GoalRegionPruner<DynamicReachNode>, PostProcessor<DynamicReachNode>>(pruning,
                                                                                             "GoalRegionPruner")
        .def(
            "__init__",
            [](pruning::GoalRegionPruner<DynamicReachNode> *self,
               const std::pair<std::pair<double, double>, double> &goal_circle) {
                auto circle = std::make_shared<Circle>(goal_circle.second);
                circle->setCenter(goal_circle.first.first, goal_circle.first.second);
                new (self) pruning::GoalRegionPruner<DynamicReachNode>{std::move(circle)};
            },
            "goal_circle"_a);
}
