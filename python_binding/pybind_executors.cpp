#include "pybind_executors.hpp"

#include "helper/world.hpp"

#include "cr_reach_flow/executors/otf_corridor_extractor.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/suites/reach_suite_factory.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::executors;

using reach_flow::driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility;
using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::semantic::splitters::SemanticSplitterParameters;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::suites::ReachSuiteFactory;

template <typename T> using DrivabilityHeuristic = std::optional<std::shared_ptr<ConnectedComponentUtility<T, double>>>;

template <typename T> auto export_reach_executor(py::module &module, const char *name) {
    return py::class_<ReachExecutor<T>, std::shared_ptr<ReachExecutor<T>>>(module, name)
        .def(
            "initialize",
            [](ReachExecutor<T> &self, size_t step, double x, double y, double v, double acc, double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("acceleration"),
            py::arg("orientation"))
        .def("compute", py::overload_cast<>(&ReachExecutor<T>::compute))
        .def("compute", py::overload_cast<int>(&ReachExecutor<T>::compute), py::arg("time_step"))
        .def("compute", py::overload_cast<int, int>(&ReachExecutor<T>::compute), py::arg("from"), py::arg("to"))
        .def("post_process", &ReachExecutor<T>::post_process, py::arg("reach_graph"))
        .def("get_post_processed_reach_graph", &ReachExecutor<T>::get_post_processed_reach_graph)
        .def_property_readonly("reach_graph", &ReachExecutor<T>::get_reach_graph);
}

template <typename T, bool MinViolation> auto export_otf_corridor_extractor(py::module &module, const char *name) {
    return py::class_<OtfCorridorExtractor<T, MinViolation>, std::shared_ptr<OtfCorridorExtractor<T, MinViolation>>>(
               module, name)
        .def(
            "initialize",
            [](OtfCorridorExtractor<T, MinViolation> &self, size_t step, double x, double y, double v, double acc,
               double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("acceleration"),
            py::arg("orientation"))
        .def("compute_next_step", &OtfCorridorExtractor<T, MinViolation>::compute_next_step)
        .def("run_to_next_goal", &OtfCorridorExtractor<T, MinViolation>::run_to_next_goal)
        .def("get_post_processed_reach_graph", &OtfCorridorExtractor<T, MinViolation>::get_post_processed_reach_graph)
        .def_property_readonly("reach_graph", &OtfCorridorExtractor<T, MinViolation>::get_reach_graph)
        .def(
            "extract_corridors",
            [](OtfCorridorExtractor<T, MinViolation> &self, int max_corridors) {
                return self.extract_corridors(nullptr, max_corridors);
            },
            py::arg("max_corridors") = std::numeric_limits<int>::max());
}

void export_executors(py::module &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    py::enum_<StepResult>(executors, "StepResult")
        .value("GOAL_REACHED", StepResult::GOAL_REACHED)
        .value("FRONTIER_EMPTY", StepResult::FRONTIER_EMPTY)
        .value("OK", StepResult::OK);

    export_reach_executor<DynamicReachNode>(executors, "DynamicReachExecutor")
        .def(py::init<int, int, std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>>(),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("initializer"),
             py::arg("processing_layer"), py::arg("post_processor") = std::nullopt);

    export_otf_corridor_extractor<DynamicReachNode, false>(executors, "DynamicOtfCorridorExtractor")
        .def(py::init<int, int, std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>,
                      DrivabilityHeuristic<DynamicReachNode>>(),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("initializer"),
             py::arg("processing_layer"), py::arg("post_processor") = std::nullopt,
             py::arg("drivability_heuristic") = std::nullopt);

    export_otf_corridor_extractor<DynamicReachNode, true>(executors, "DynamicMinViolationCorridorExtractor")
        .def(py::init<int, int, std::shared_ptr<reach_flow::model_checking::FiniteAutomaton>,
                      std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>,
                      DrivabilityHeuristic<DynamicReachNode>>(),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("automaton"), py::arg("initializer"),
             py::arg("processing_layer"), py::arg("post_processor") = std::nullopt,
             py::arg("drivability_heuristic") = std::nullopt);

    export_reach_executor<CollisionReachNode>(executors, "CollisionReachExecutor")
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty) {
                 return ReachExecutor<CollisionReachNode>{
                     initial_time_step, final_time_step,
                     ReachSuiteFactory::make_cartesian_collision_reach_suite(dt, point_mass_params, collision_checker,
                                                                             initial_uncertainty)};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"))
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                 return ReachExecutor<CollisionReachNode>{
                     initial_time_step, final_time_step,
                     ReachSuiteFactory::make_collision_reach_suite(dt, point_mass_params, collision_checker,
                                                                   initial_uncertainty, ccs)};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("ccs"));

    export_otf_corridor_extractor<CollisionReachNode, false>(executors, "CollisionOtfCorridorExtractor")
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const DrivabilityHeuristic<CollisionReachNode> &drivability_heuristic) {
                 return OtfCorridorExtractor<CollisionReachNode>{
                     initial_time_step, final_time_step,
                     ReachSuiteFactory::make_cartesian_collision_reach_suite(dt, point_mass_params, collision_checker,
                                                                             initial_uncertainty),
                     drivability_heuristic};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"),
             py::arg("drivability_heuristic") = std::nullopt)
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const geometry::CurvilinearCoordinateSystemPtr &ccs,
                         const DrivabilityHeuristic<CollisionReachNode> &drivability_heuristic) {
                 return OtfCorridorExtractor<CollisionReachNode>{
                     initial_time_step, final_time_step,
                     ReachSuiteFactory::make_collision_reach_suite(dt, point_mass_params, collision_checker,
                                                                   initial_uncertainty, ccs),
                     drivability_heuristic};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("ccs"),
             py::arg("drivability_heuristic") = std::nullopt);

    export_reach_executor<SemanticReachNode>(executors, "SemanticReachExecutor")
        .def(
            py::init([](int initial_time_step, int final_time_step, double dt,
                        const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
                        const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                        const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                        const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                return ReachExecutor<SemanticReachNode>{initial_time_step, final_time_step,
                                                        ReachSuiteFactory::make_semantic_reach_suite(
                                                            dt, point_mass_params, splitter_params, collision_checker,
                                                            initial_uncertainty, ltlf_specifications, world, ccs)};
            }),
            py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
            py::arg("splitter_parameters"), py::arg("collision_checker"), py::arg("initial_uncertainty"),
            py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"));

    export_otf_corridor_extractor<SemanticReachNode, false>(executors, "SemanticOtfCorridorExtractor")
        .def(
            py::init([](int initial_time_step, int final_time_step, double dt,
                        const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
                        const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                        const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                        const geometry::CurvilinearCoordinateSystemPtr &ccs,
                        const DrivabilityHeuristic<SemanticReachNode> &drivability_heuristic) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                return OtfCorridorExtractor<SemanticReachNode>{
                    initial_time_step, final_time_step,
                    ReachSuiteFactory::make_semantic_reach_suite(dt, point_mass_params, splitter_params,
                                                                 collision_checker, initial_uncertainty,
                                                                 ltlf_specifications, world, ccs),
                    drivability_heuristic};
            }),
            py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
            py::arg("splitter_parameters"), py::arg("collision_checker"), py::arg("initial_uncertainty"),
            py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"),
            py::arg("drivability_heuristic") = std::nullopt);

    export_otf_corridor_extractor<SemanticReachNode, true>(executors, "SemanticMinViolationCorridorExtractor")
        .def(
            py::init([](int initial_time_step, int final_time_step, double dt,
                        const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
                        const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                        const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                        const geometry::CurvilinearCoordinateSystemPtr &ccs,
                        const DrivabilityHeuristic<SemanticReachNode> &drivability_heuristic) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                auto automaton =
                    std::make_shared<reach_flow::model_checking::FiniteAutomaton>(ltlf_specifications, true);
                auto suite = ReachSuiteFactory::make_semantic_reach_suite(dt, point_mass_params, splitter_params,
                                                                          collision_checker, initial_uncertainty,
                                                                          automaton, world, ccs);
                return OtfCorridorExtractor<SemanticReachNode, true>{
                    initial_time_step, final_time_step, std::move(automaton), std::move(suite), drivability_heuristic};
            }),
            py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
            py::arg("splitter_parameters"), py::arg("collision_checker"), py::arg("initial_uncertainty"),
            py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"),
            py::arg("drivability_heuristic") = std::nullopt);
}
