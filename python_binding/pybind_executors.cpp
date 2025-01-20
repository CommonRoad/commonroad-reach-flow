#include "pybind_executors.hpp"

#include "helper/cc_wrappers.hpp"
#include "helper/world.hpp"

#include "cr_reach_flow/executors/heuristic_computation.hpp"
#include "cr_reach_flow/executors/otf_corridor_extractor.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/suites/reach_suite_factory.hpp"

#include <pybind11/stl.h>
#include <vector>

using namespace reach_flow::executors;

using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::layers::semantic::splitters::SemanticSplitterParameters;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::suites::ReachSuiteFactory;

template <typename T> auto export_reach_executor(py::module &module, const char *name) {
    return py::class_<ReachExecutor<T>, std::shared_ptr<ReachExecutor<T>>>(module, name)
        .def(
            "initialize",
            [](ReachExecutor<T> &self, size_t step, double x, double y, double v, double acc, double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("acceleration"),
            py::arg("orientation"))
        .def("compute", py::overload_cast<int>(&ReachExecutor<T>::compute), py::arg("time_step"))
        .def("compute", py::overload_cast<int, int>(&ReachExecutor<T>::compute), py::arg("from"), py::arg("to"))
        .def("get_post_processed_reach_graph", &ReachExecutor<T>::get_post_processed_reach_graph)
        .def_property_readonly("reach_graph", &ReachExecutor<T>::get_reach_graph);
}

template <typename T> auto export_otf_corridor_extractor(py::module &module, const char *name) {
    return py::class_<OtfCorridorExtractor<T>, std::shared_ptr<OtfCorridorExtractor<T>>>(module, name)
        .def(
            "initialize",
            [](OtfCorridorExtractor<T> &self, size_t step, double x, double y, double v, double acc,
               double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("acceleration"),
            py::arg("orientation"))
        // .def("compute_next_corridor", py::overload_cast<int>(&OtfCorridorExtractor<T>::compute_next_corridor),
        //      py::arg("time_step"))
        .def(
            "compute_next_corridor",
            [](OtfCorridorExtractor<T> &self, int from, int to, double delt, double acc_lon_max,
               const reach_flow::model_checking::FiniteAutomaton &automaton) {
                return self.compute_next_corridor(from, to, delt, acc_lon_max, automaton);
            },
            py::arg("from"), py::arg("to"), py::arg("dt"), py::arg("a_lon_max"), py::arg("automaton"))
        .def("get_post_processed_reach_graph", &OtfCorridorExtractor<T>::get_post_processed_reach_graph)
        // .def_property_readonly("reach_graph", &OtfCorridorExtractor<T>::get_reach_graph)
        .def(
            "extract_corridors",
            [](const OtfCorridorExtractor<T> &self, int max_corridors) {
                return self.extract_corridors(nullptr, max_corridors);
            },
            py::arg("max_corridors") = std::numeric_limits<int>::max());
}

// template <typename T> auto export_heuristic_computation(py::module &module, const char *name) {
//     return py::class_<HeuristicComputation<T>, std::shared_ptr<HeuristicComputation<T>>>(module, name)
//         .def(py::init<double>(), py::arg("initial_velocity"))
//         .def("compute_utilities", &HeuristicComputation<T>::compute_utilities, py::arg("reach_graph"),
//              py::arg("time_step"), py::arg("dt"), py::arg("a_lon_max"), py::arg("automaton"))
//         .def("compute_drivability_utilities", &HeuristicComputation<T>::compute_drivability_utilities,
//              py::arg("reach_graph"), py::arg("conn_comps"), py::arg("vertices"), py::arg("time_step"),
//              py::arg("dt"), py::arg("a_lon_max"))
//         .def("compute_area_utilities", &HeuristicComputation<T>::compute_area_utilities, py::arg("conn_comps"),
//              py::arg("reach_nodes"), py::arg("vertices"))
//         .def("compute_velocity_utilities", &HeuristicComputation<T>::compute_velocity_utilities,
//         py::arg("conn_comps"),
//              py::arg("reach_nodes"), py::arg("vertices"), py::arg("time_step"));
// }

void export_executors(py::module &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    export_reach_executor<DynamicReachNode>(executors, "DynamicReachExecutor")
        .def(py::init<std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>>(),
             py::arg("initializer"), py::arg("processing_layer"), py::arg("post_processor") = std::nullopt);
    export_otf_corridor_extractor<DynamicReachNode>(executors, "DynamicOtfCorridorExtractor")
        .def(py::init<std::shared_ptr<reach_flow::initializers::NodeInitializer<DynamicReachNode>>,
                      std::shared_ptr<reach_flow::layers::Layer<DynamicReachNode>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<DynamicReachNode>>>>(),
             py::arg("initializer"), py::arg("processing_layer"), py::arg("post_processor") = std::nullopt);
    // export_heuristic_computation<DynamicReachNode>(executors, "DynamicHeuristicComputation");

    export_reach_executor<CollisionReachNode>(executors, "CollisionReachExecutor")
        .def(py::init([](double dt, const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty) {
                 return ReachExecutor<CollisionReachNode>{ReachSuiteFactory::make_cartesian_collision_reach_suite(
                     dt, point_mass_params, collision_checker, initial_uncertainty)};
             }),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"))
        .def(py::init([](double dt, const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const CLCSWrapper &ccs) {
                 return ReachExecutor<CollisionReachNode>{ReachSuiteFactory::make_collision_reach_suite(
                     dt, point_mass_params, collision_checker, initial_uncertainty, ccs.inner)};
             }),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"), py::arg("ccs"));
    // export_otf_corridor_extractor<CollisionReachNode>(executors, "CollisionOtfCorridorExtractor")
    //     .def(py::init([](double dt, const PointMassParameters &point_mass_params,
    //                      const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty) {
    //              return OtfCorridorExtractor<CollisionReachNode>{
    //                  ReachSuiteFactory::make_cartesian_collision_reach_suite(dt, point_mass_params,
    //                  collision_checker,
    //                                                                          initial_uncertainty)};
    //          }),
    //          py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
    //          py::arg("initial_uncertainty"))
    //     .def(py::init([](double dt, const PointMassParameters &point_mass_params,
    //                      const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
    //                      const CLCSWrapper &ccs) {
    //              return OtfCorridorExtractor<CollisionReachNode>{ReachSuiteFactory::make_collision_reach_suite(
    //                  dt, point_mass_params, collision_checker, initial_uncertainty, ccs.inner)};
    //          }),
    //          py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
    //          py::arg("initial_uncertainty"), py::arg("ccs"));
    // export_heuristic_computation<CollisionReachNode>(executors, "CollisionHeuristicComputation");

    export_reach_executor<SemanticReachNode>(executors, "SemanticReachExecutor")
        .def(py::init([](double dt, const PointMassParameters &point_mass_params,
                         const SemanticSplitterParameters &splitter_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                         const CLCSWrapper &ccs) {
                 auto world = pybind_helper::open_world(scenario_path, dt);
                 return ReachExecutor<SemanticReachNode>{ReachSuiteFactory::make_semantic_reach_suite(
                     dt, point_mass_params, splitter_params, collision_checker, initial_uncertainty,
                     ltlf_specifications, world, ccs.inner)};
             }),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("splitter_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("ltlf_specifications"),
             py::arg("scenario_path"), py::arg("ccs"));

    export_otf_corridor_extractor<SemanticReachNode>(executors, "SemanticOtfCorridorExtractor")
        .def(py::init([](double dt, const PointMassParameters &point_mass_params,
                         const SemanticSplitterParameters &splitter_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                         const CLCSWrapper &ccs) {
                 auto world = pybind_helper::open_world(scenario_path, dt);
                 return OtfCorridorExtractor<SemanticReachNode>{ReachSuiteFactory::make_semantic_reach_suite(
                     dt, point_mass_params, splitter_params, collision_checker, initial_uncertainty,
                     ltlf_specifications, world, ccs.inner)};
             }),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("splitter_parameters"),
             py::arg("collision_checker"), py::arg("initial_uncertainty"), py::arg("ltlf_specifications"),
             py::arg("scenario_path"), py::arg("ccs"));
    // export_heuristic_computation<SemanticReachNode>(executors, "SemanticHeuristicComputation");
}
