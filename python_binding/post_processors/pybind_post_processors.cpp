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

#include <pybind11/stl.h>

using namespace reach_flow::post_processors;

using reach_flow::model_checking::FiniteAutomaton;
using reach_flow::nodes::DynamicReachNode;

void export_post_processors(py::module &module) {
    auto post_processors = module.def_submodule("post_processors", "Classes representing post-processing steps.");

    py::class_<PostProcessor<DynamicReachNode>, std::shared_ptr<PostProcessor<DynamicReachNode>>>(post_processors,
                                                                                                  "PostProcessor")
        .def("process", &PostProcessor<DynamicReachNode>::process, py::arg("reach_graph"));

    py::class_<CenterToRearShifter<DynamicReachNode>, std::shared_ptr<CenterToRearShifter<DynamicReachNode>>,
               PostProcessor<DynamicReachNode>>(post_processors, "CenterToRearShifter")
        .def(py::init<double>(), py::arg("rear_wheelbase"));

    export_meta_post_processors(post_processors);
    export_pruning(post_processors);
}

void export_meta_post_processors(py::module &module) {
    auto meta = module.def_submodule("meta", "Meta post-processors that combine other post-processors.");

    py::class_<meta::Sequential<DynamicReachNode>, std::shared_ptr<meta::Sequential<DynamicReachNode>>,
               PostProcessor<DynamicReachNode>>(meta, "Sequential")
        .def(py::init<std::vector<std::shared_ptr<PostProcessor<DynamicReachNode>>> &>(), py::arg("post_processors"));
}

void export_pruning(py::module &module) {
    auto pruning = module.def_submodule("pruning", "Post-processors that prune nodes from the reachability graph.");

    py::class_<pruning::DanglingNodePruner<DynamicReachNode>,
               std::shared_ptr<pruning::DanglingNodePruner<DynamicReachNode>>, PostProcessor<DynamicReachNode>>(
        pruning, "DanglingNodePruner")
        .def(py::init<>());

    py::class_<pruning::SemanticFinalStatePruner<DynamicReachNode>,
               std::shared_ptr<pruning::SemanticFinalStatePruner<DynamicReachNode>>, PostProcessor<DynamicReachNode>>(
        pruning, "SemanticFinalStatePruner")
        .def(py::init<std::shared_ptr<FiniteAutomaton>>(), py::arg("automaton"));

    py::class_<pruning::GoalRegionPruner<DynamicReachNode>,
               std::shared_ptr<pruning::GoalRegionPruner<DynamicReachNode>>, PostProcessor<DynamicReachNode>>(
        pruning, "GoalRegionPruner")
        .def(py::init([](const std::pair<std::pair<double, double>, double> &goal_circle) {
                 auto circle = std::make_shared<Circle>(goal_circle.second);
                 circle->setCenter(goal_circle.first.first, goal_circle.first.second);
                 return pruning::GoalRegionPruner<DynamicReachNode>{std::move(circle)};
             }),
             py::arg("goal_circle"));
}
