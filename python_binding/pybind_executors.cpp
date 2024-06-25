#include "pybind_executors.hpp"

#include "helper/world.hpp"

#include "cr_reach_flow/executors/collision_reach_executor.hpp"
#include "cr_reach_flow/executors/otf_corridor_extractor.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/semantic_reach_executor.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::executors;

using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename T> void export_reach_executor(py::module &module, const char *name) {
    py::class_<ReachExecutor<T>, std::shared_ptr<ReachExecutor<T>>>(module, name)
        .def(py::init<std::shared_ptr<reach_flow::initializers::NodeInitializer<T>>,
                      std::shared_ptr<reach_flow::layers::Layer<T>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>>>(),
             py::arg("initializer"), py::arg("processing_layer"), py::arg("post_processor") = std::nullopt)
        .def(
            "initialize",
            [](ReachExecutor<T> &self, size_t step, double x, double y, double v, double orientation) {
                self.initialize(State{step, x, y, v, 0, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("orientation"))
        .def("compute", py::overload_cast<int>(&ReachExecutor<T>::compute), py::arg("time_step"))
        .def("compute", py::overload_cast<int, int>(&ReachExecutor<T>::compute), py::arg("from"), py::arg("to"))
        .def("get_post_processed_reach_graph", &ReachExecutor<T>::get_post_processed_reach_graph)
        .def_property_readonly("reach_graph", &ReachExecutor<T>::get_reach_graph);
}

template <typename T> void export_otf_corridor_extractor(py::module &module, const char *name) {
    py::class_<OtfCorridorExtractor<T>, std::shared_ptr<OtfCorridorExtractor<T>>>(module, name)
        .def(py::init<std::shared_ptr<reach_flow::initializers::NodeInitializer<T>>,
                      std::shared_ptr<reach_flow::layers::Layer<T>>,
                      std::optional<std::shared_ptr<reach_flow::post_processors::PostProcessor<T>>>>(),
             py::arg("initializer"), py::arg("processing_layer"), py::arg("post_processor") = std::nullopt)
        .def(
            "initialize",
            [](OtfCorridorExtractor<T> &self, size_t step, double x, double y, double v, double orientation) {
                self.initialize(State{step, x, y, v, 0, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("orientation"))
        .def("compute_next_corridor", py::overload_cast<int>(&OtfCorridorExtractor<T>::compute_next_corridor),
             py::arg("time_step"))
        .def("compute_next_corridor", py::overload_cast<int, int>(&OtfCorridorExtractor<T>::compute_next_corridor),
             py::arg("from"), py::arg("to"))
        .def("get_post_processed_reach_graph", &OtfCorridorExtractor<T>::get_post_processed_reach_graph)
        .def_property_readonly("reach_graph", &OtfCorridorExtractor<T>::get_reach_graph)
        .def(
            "extract_corridors",
            [](const OtfCorridorExtractor<T> &self, int max_corridors) {
                return self.extract_corridors(nullptr, max_corridors);
            },
            py::arg("max_corridors") = std::numeric_limits<int>::max());
}

void export_executors(py::module &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    export_reach_executor<DynamicReachNode>(executors, "DynamicReachExecutor");
    export_otf_corridor_extractor<DynamicReachNode>(executors, "DynamicOtfCorridorExtractor");

    export_reach_executor<CollisionReachNode>(executors, "CollisionReachExecutorBase");
    py::class_<CollisionReachExecutor, std::shared_ptr<CollisionReachExecutor>, ReachExecutor<CollisionReachNode>>(
        executors, "CollisionReachExecutor")
        .def(py::init<double, PointMassParameters, collision::CollisionCheckerPtr, double>(), py::arg("dt"),
             py::arg("point_mass_parameters"), py::arg("collision_checker"), py::arg("initial_uncertainty"))
        .def(py::init<double, PointMassParameters, collision::CollisionCheckerPtr, double,
                      geometry::CurvilinearCoordinateSystemPtr>(),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"), py::arg("ccs"));

    export_reach_executor<SemanticReachNode>(executors, "SemanticReachExecutorBase");
    py::class_<SemanticReachExecutor, std::shared_ptr<SemanticReachExecutor>, ReachExecutor<SemanticReachNode>>(
        executors, "SemanticReachExecutor")
        .def(py::init([](double dt, const PointMassParameters &point_mass_params,
                         const collision::CollisionCheckerPtr &collision_checker, double initial_uncertainty,
                         const std::vector<std::string> &ltlf_specifications, const std::string &scenario_path,
                         const geometry::CurvilinearCoordinateSystemPtr &ccs) {
                 auto world = pybind_helper::open_world(scenario_path, dt);
                 return SemanticReachExecutor{
                     dt, point_mass_params, collision_checker, initial_uncertainty, ltlf_specifications, world, ccs};
             }),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"), py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"));
}
