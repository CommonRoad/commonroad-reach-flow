#include "pybind_executors.hpp"

#include "cr_reach_flow/executors/collision_reach_executor.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/semantic_reach_executor.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/interfaces/commonroad/input_utils.h>
#include <pybind11/stl.h>

using namespace reach_flow::executors;

using reach_flow::layers::propagation::PointMassParameters;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename T> void export_reach_executor(py::module &module, const char *name) {
    py::class_<ReachExecutor<T>, std::shared_ptr<ReachExecutor<T>>>(module, name)
        .def(py::init<std::shared_ptr<reach_flow::initializers::NodeInitializer<T>>,
                      std::shared_ptr<reach_flow::layers::Layer<T>>>(),
             py::arg("initializer"), py::arg("processing_layer"))
        .def("get_nodes", &ReachExecutor<T>::get_nodes, py::arg("time_step"))
        .def(
            "initialize",
            [](ReachExecutor<T> &self, size_t step, double x, double y, double v, double orientation) {
                self.initialize(State{step, x, y, v, 0, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("orientation"))
        .def("compute", py::overload_cast<int>(&ReachExecutor<T>::compute), py::arg("time_step"))
        .def("compute", py::overload_cast<int, int>(&ReachExecutor<T>::compute), py::arg("from"), py::arg("to"));
}

void export_executors(py::module &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    export_reach_executor<DynamicReachNode>(executors, "DynamicReachExecutor");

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
                 // Create environment model
                 const auto &[obstacles, roadNetwork, scenario_dt] = InputUtils::getDataFromCommonRoad(scenario_path);
                 assert(dt == scenario_dt); // TODO: Resample world instead of imposing this restriction
                 // World always starts at time 0 and we don't have any ego vehicles in the world
                 auto world = std::make_shared<World>("reachFlowWorld", 0, roadNetwork,
                                                      std::vector<std::shared_ptr<Obstacle>>{}, obstacles, dt);

                 return SemanticReachExecutor{
                     dt, point_mass_params, collision_checker, initial_uncertainty, ltlf_specifications, world, ccs};
             }),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"), py::arg("ltlf_specifications"), py::arg("scenario_path"), py::arg("ccs"));
}
