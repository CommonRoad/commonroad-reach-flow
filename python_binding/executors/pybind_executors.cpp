#include "pybind_executors.hpp"

#include "../helper/world.hpp"
#include "pybind_frontiers.hpp"

#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/reachability_analysis.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/suites/reach_suite_factory.hpp"

#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::executors;

using reach_flow::driving_corridor::cost_functions::LazyLexValue;
using reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost;
using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::semantic::splitters::SemanticSplitterParameters;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::suites::ReachSuiteFactory;

template <typename T> using DrivabilityCost = std::shared_ptr<ConnectedComponentCost<T, double>>;

template <typename T> auto export_reach_executor(nb::module_ &module, const char *name) {
    return nb::class_<ReachExecutor<T>>(module, name)
        .def(
            "initialize",
            [](ReachExecutor<T> &self, size_t step, double x, double y, double v, double acc, double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            "time_step"_a, "x_pos"_a, "y_pos"_a, "velocity"_a, "acceleration"_a, "orientation"_a)
        .def("compute", nb::overload_cast<>(&ReachExecutor<T>::compute))
        .def("compute", nb::overload_cast<int>(&ReachExecutor<T>::compute), "time_step"_a)
        .def("compute", nb::overload_cast<int, int>(&ReachExecutor<T>::compute), "from"_a, "to"_a)
        .def("post_process", &ReachExecutor<T>::post_process, "reach_graph"_a)
        .def("get_post_processed_reach_graph", &ReachExecutor<T>::get_post_processed_reach_graph)
        .def_prop_ro("reach_graph", &ReachExecutor<T>::get_reach_graph);
}

template <typename T> auto export_reachability_analysis(nb::module_ &module, const char *name) {
    return nb::class_<ReachabilityAnalysis<T>>(module, name)
        .def(
            "initialize",
            [](ReachabilityAnalysis<T> &self, size_t step, double x, double y, double v, double acc,
               double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            "time_step"_a, "x_pos"_a, "y_pos"_a, "velocity"_a, "acceleration"_a, "orientation"_a)
        .def("compute_next_step", &ReachabilityAnalysis<T>::compute_next_step)
        .def("run_to_next_goal", &ReachabilityAnalysis<T>::run_to_next_goal)
        .def("get_post_processed_reach_graph", &ReachabilityAnalysis<T>::get_post_processed_reach_graph)
        .def_prop_ro("reach_graph", &ReachabilityAnalysis<T>::get_reach_graph);
}

void export_executors(nb::module_ &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    export_frontiers(executors);

    nb::enum_<StepResult>(executors, "StepResult")
        .value("GOAL_REACHED", StepResult::GOAL_REACHED)
        .value("FRONTIER_EMPTY", StepResult::FRONTIER_EMPTY)
        .value("OK", StepResult::OK);

    export_reach_executor<DynamicReachNode>(executors, "DynamicReachExecutor")
        .def(nb::init<int, int, std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>>(),
             "initial_time_step"_a, "final_time_step"_a, "initializer"_a, "processing_layer"_a,
             "post_processor"_a = nb::none());

    export_reachability_analysis<DynamicReachNode>(executors, "DynamicReachabilityAnalysis")
        .def(nb::init<int, int, std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>,
                      std::optional<std::shared_ptr<frontiers::Frontier<DynamicReachNode>>>>(),
             "initial_time_step"_a, "final_time_step"_a, "initializer"_a, "processing_layer"_a,
             "post_processor"_a = nb::none(), "frontier"_a = nb::none());

    export_reach_executor<CollisionReachNode>(executors, "CollisionReachExecutor")
        .def(
            "__init__",
            [](ReachExecutor<CollisionReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
               double initial_uncertainty) {
                new (self) ReachExecutor{initial_time_step, final_time_step,
                                         ReachSuiteFactory::make_cartesian_collision_reach_suite(
                                             dt, point_mass_params, collision_checker, initial_uncertainty)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "collision_checker"_a,
            "initial_uncertainty"_a)
        .def(
            "__init__",
            [](ReachExecutor<CollisionReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
               double initial_uncertainty, const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                new (self) ReachExecutor{initial_time_step, final_time_step,
                                         ReachSuiteFactory::make_collision_reach_suite(
                                             dt, point_mass_params, collision_checker, initial_uncertainty, ccs)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "collision_checker"_a,
            "initial_uncertainty"_a, "ccs"_a);

    export_reachability_analysis<CollisionReachNode>(executors, "CollisionReachabilityAnalysis")
        .def(
            "__init__",
            [](ReachabilityAnalysis<CollisionReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
               double initial_uncertainty,
               std::optional<std::shared_ptr<frontiers::Frontier<CollisionReachNode>>> frontier) {
                new (self) ReachabilityAnalysis{initial_time_step, final_time_step,
                                                ReachSuiteFactory::make_cartesian_collision_reach_suite(
                                                    dt, point_mass_params, collision_checker, initial_uncertainty),
                                                std::move(frontier)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "collision_checker"_a,
            "initial_uncertainty"_a, "frontier"_a = nb::none())
        .def(
            "__init__",
            [](ReachabilityAnalysis<CollisionReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const collision::CollisionCheckerPtr &collision_checker,
               double initial_uncertainty, const geometry::CurvilinearCoordinateSystemPtr &ccs,
               std::optional<std::shared_ptr<frontiers::Frontier<CollisionReachNode>>> frontier) {
                new (self) ReachabilityAnalysis{initial_time_step, final_time_step,
                                                ReachSuiteFactory::make_collision_reach_suite(
                                                    dt, point_mass_params, collision_checker, initial_uncertainty, ccs),
                                                std::move(frontier)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "collision_checker"_a,
            "initial_uncertainty"_a, "ccs"_a, "frontier"_a = nb::none());

    export_reach_executor<SemanticReachNode>(executors, "SemanticReachExecutor")
        .def(
            "__init__",
            [](ReachExecutor<SemanticReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
               const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
               const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
               const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                new (self) ReachExecutor{initial_time_step, final_time_step,
                                         ReachSuiteFactory::make_semantic_reach_suite(
                                             dt, point_mass_params, splitter_params, collision_checker,
                                             initial_uncertainty, ltlf_specifications, world, ccs)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "splitter_parameters"_a,
            "collision_checker"_a, "initial_uncertainty"_a, "ltlf_specifications"_a, "scenario_path"_a, "ccs"_a)
        .def(
            "__init__",
            [](ReachExecutor<SemanticReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
               const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
               const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
               const std::string &scenario_path, const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                new (self) ReachExecutor{initial_time_step, final_time_step,
                                         ReachSuiteFactory::make_semantic_reach_suite(
                                             dt, point_mass_params, splitter_params, collision_checker,
                                             initial_uncertainty, automaton, world, ccs)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "splitter_parameters"_a,
            "collision_checker"_a, "initial_uncertainty"_a, "automaton"_a, "scenario_path"_a, "ccs"_a);

    export_reachability_analysis<SemanticReachNode>(executors, "SemanticReachabilityAnalysis")
        .def(
            "__init__",
            [](ReachabilityAnalysis<SemanticReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
               const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
               const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
               const geometry::CurvilinearCoordinateSystemPtr &ccs,
               std::optional<std::shared_ptr<frontiers::Frontier<SemanticReachNode>>> frontier) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                new (self) ReachabilityAnalysis{initial_time_step, final_time_step,
                                                ReachSuiteFactory::make_semantic_reach_suite(
                                                    dt, point_mass_params, splitter_params, collision_checker,
                                                    initial_uncertainty, ltlf_specifications, world, ccs),
                                                std::move(frontier)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "splitter_parameters"_a,
            "collision_checker"_a, "initial_uncertainty"_a, "ltlf_specifications"_a, "scenario_path"_a, "ccs"_a,
            "frontier"_a = nb::none())
        .def(
            "__init__",
            [](ReachabilityAnalysis<SemanticReachNode> *self, int initial_time_step, int final_time_step, double dt,
               const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
               const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
               const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
               const std::string &scenario_path, const geometry::CurvilinearCoordinateSystemPtr &ccs,
               std::optional<std::shared_ptr<frontiers::Frontier<SemanticReachNode>>> frontier) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                new (self) ReachabilityAnalysis{initial_time_step, final_time_step,
                                                ReachSuiteFactory::make_semantic_reach_suite(
                                                    dt, point_mass_params, splitter_params, collision_checker,
                                                    initial_uncertainty, automaton, world, ccs),
                                                std::move(frontier)};
            },
            "initial_time_step"_a, "final_time_step"_a, "dt"_a, "point_mass_parameters"_a, "splitter_parameters"_a,
            "collision_checker"_a, "initial_uncertainty"_a, "automaton"_a, "scenario_path"_a, "ccs"_a,
            "frontier"_a = nb::none());
}
