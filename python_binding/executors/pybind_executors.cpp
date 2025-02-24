#include "pybind_executors.hpp"

#include "../helper/world.hpp"

#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/frontier_factory.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/reachability_analysis.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/suites/reach_suite_factory.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::executors;

using reach_flow::driving_corridor::cost_functions::LazyLexValue;
using reach_flow::driving_corridor::cost_functions::connected_component::ConnectedComponentCost;
using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::semantic::splitters::SemanticSplitterParameters;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::suites::ReachSuiteFactory;

template <typename T> using Drivabilitycost = std::shared_ptr<ConnectedComponentCost<T, double>>;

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

template <typename T> auto export_reachability_analysis(py::module &module, const char *name) {
    return py::class_<ReachabilityAnalysis<T>, std::shared_ptr<ReachabilityAnalysis<T>>>(module, name)
        .def(
            "initialize",
            [](ReachabilityAnalysis<T> &self, size_t step, double x, double y, double v, double acc,
               double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("acceleration"),
            py::arg("orientation"))
        .def("compute_next_step", &ReachabilityAnalysis<T>::compute_next_step)
        .def("run_to_next_goal", &ReachabilityAnalysis<T>::run_to_next_goal)
        .def("get_post_processed_reach_graph", &ReachabilityAnalysis<T>::get_post_processed_reach_graph)
        .def_property_readonly("reach_graph", &ReachabilityAnalysis<T>::get_reach_graph);
}

void export_executors(py::module &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    export_frontiers(executors);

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

    export_reachability_analysis<DynamicReachNode>(executors, "DynamicReachabilityAnalysis")
        .def(py::init<int, int, std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>,
                      std::optional<std::shared_ptr<frontiers::Frontier<DynamicReachNode>>>>(),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("initializer"),
             py::arg("processing_layer"), py::arg("post_processor") = std::nullopt, py::arg("frontier") = std::nullopt);

    export_reach_executor<CollisionReachNode>(executors, "CollisionReachExecutor")
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty) {
                 return ReachExecutor{initial_time_step, final_time_step,
                                      ReachSuiteFactory::make_cartesian_collision_reach_suite(
                                          dt, point_mass_params, collision_checker, initial_uncertainty)};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"))
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                 return ReachExecutor{initial_time_step, final_time_step,
                                      ReachSuiteFactory::make_collision_reach_suite(
                                          dt, point_mass_params, collision_checker, initial_uncertainty, ccs)};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("ccs"));

    export_reachability_analysis<CollisionReachNode>(executors, "CollisionReachabilityAnalysis")
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         std::optional<std::shared_ptr<frontiers::Frontier<CollisionReachNode>>> frontier) {
                 return ReachabilityAnalysis{initial_time_step, final_time_step,
                                             ReachSuiteFactory::make_cartesian_collision_reach_suite(
                                                 dt, point_mass_params, collision_checker, initial_uncertainty),
                                             std::move(frontier)};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("frontier") = std::nullopt)
        .def(py::init([](int initial_time_step, int final_time_step, double dt,
                         const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const geometry::CurvilinearCoordinateSystemPtr &ccs,
                         std::optional<std::shared_ptr<frontiers::Frontier<CollisionReachNode>>> frontier) {
                 return ReachabilityAnalysis{initial_time_step, final_time_step,
                                             ReachSuiteFactory::make_collision_reach_suite(
                                                 dt, point_mass_params, collision_checker, initial_uncertainty, ccs),
                                             std::move(frontier)};
             }),
             py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("ccs"),
             py::arg("frontier") = std::nullopt);

    export_reach_executor<SemanticReachNode>(executors, "SemanticReachExecutor")
        .def(
            py::init([](int initial_time_step, int final_time_step, double dt,
                        const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
                        const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                        const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                        const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                return ReachExecutor{initial_time_step, final_time_step,
                                     ReachSuiteFactory::make_semantic_reach_suite(
                                         dt, point_mass_params, splitter_params, collision_checker, initial_uncertainty,
                                         ltlf_specifications, world, ccs)};
            }),
            py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
            py::arg("splitter_parameters"), py::arg("collision_checker"), py::arg("initial_uncertainty"),
            py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"));

    export_reachability_analysis<SemanticReachNode>(executors, "SemanticReachabilityAnalysis")
        .def(
            py::init([](int initial_time_step, int final_time_step, double dt,
                        const PointMassParameters &point_mass_params, const SemanticSplitterParameters &splitter_params,
                        const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                        const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                        const geometry::CurvilinearCoordinateSystemPtr &ccs,
                        std::optional<std::shared_ptr<frontiers::Frontier<SemanticReachNode>>> frontier) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                return ReachabilityAnalysis{initial_time_step, final_time_step,
                                            ReachSuiteFactory::make_semantic_reach_suite(
                                                dt, point_mass_params, splitter_params, collision_checker,
                                                initial_uncertainty, ltlf_specifications, world, ccs),
                                            std::move(frontier)};
            }),
            py::arg("initial_time_step"), py::arg("final_time_step"), py::arg("dt"), py::arg("point_mass_parameters"),
            py::arg("splitter_parameters"), py::arg("collision_checker"), py::arg("initial_uncertainty"),
            py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"),
            py::arg("frontier") = std::nullopt);
}

template <typename T> auto export_frontier(py::module &module, const char *name) {
    return py::class_<frontiers::Frontier<T>, std::shared_ptr<frontiers::Frontier<T>>>(module, name);
}

template <typename T> auto export_frontier_factory(py::module &module, const char *name) {
    auto factory = py::class_<frontiers::FrontierFactory<T>>(module, name);
    factory
        .def_static("make_breadth_first_search_frontier",
                    &frontiers::FrontierFactory<T>::make_breadth_first_search_frontier)
        .def_static("make_speedy_search_frontier",
                    &frontiers::FrontierFactory<T>::template make_speedy_search_frontier<double>,
                    py::arg("drivability_cost"))
        .def_static("make_uniform_cost_search_frontier",
                    &frontiers::FrontierFactory<T>::make_uniform_cost_search_frontier, py::arg("drivability_cost"))
        .def_static("make_a_star_search_frontier", &frontiers::FrontierFactory<T>::make_a_star_search_frontier,
                    py::arg("drivability_cost"), py::arg("drivability_heuristic"))
        .def_static("make_greedy_best_first_search_frontier",
                    &frontiers::FrontierFactory<T>::template make_greedy_best_first_search_frontier<double>,
                    py::arg("drivability_heuristic"));
    if constexpr (reach_flow::layers::semantic::SemanticSplittable<T>) {
        factory.def_static("make_min_violation_speedy_search_frontier",
                           &frontiers::FrontierFactory<T>::template make_min_violation_speedy_search_frontier<double>,
                           py::arg("drivability_cost"), py::arg("automaton"), py::arg("final_time_step"));
    }

    return factory;
}

void export_frontiers(py::module &module) {
    auto frontiers = module.def_submodule("frontiers", "Frontiers for reachability analysis.");

    export_frontier<DynamicReachNode>(frontiers, "DynamicFrontier");
    export_frontier<CollisionReachNode>(frontiers, "CollisionFrontier");
    export_frontier<SemanticReachNode>(frontiers, "SemanticFrontier");

    export_frontier_factory<DynamicReachNode>(frontiers, "DynamicFrontierFactory");
    export_frontier_factory<CollisionReachNode>(frontiers, "CollisionFrontierFactory");
    export_frontier_factory<SemanticReachNode>(frontiers, "SemanticFrontierFactory");
}
