#include "pybind_executors.hpp"

#include "cr_reach_flow/executors/reach_set.hpp"
#include "cr_reach_flow/executors/semantic_reach_set.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::executors;

void export_executors(py::module &module) {
    auto executors = module.def_submodule("executors", "Executors for reachability analysis.");

    py::class_<ReachSet, std::shared_ptr<ReachSet>>(executors, "ReachSet")
        // .def(py::init<std::unique_ptr<reach_flow::layers::Layer<reach_flow::sets::BaseSet>>>(),
        // py::arg("processing_layer"))
        .def("get_nodes", &ReachSet::get_nodes, py::arg("time_step"))
        .def(
            "initialize",
            [](ReachSet &self, size_t step, double x, double y, double v, double orientation) {
                self.initialize(State{step, x, y, v, 0, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("orientation"))
        .def("compute", py::overload_cast<int>(&ReachSet::compute), py::arg("time_step"))
        .def("compute", py::overload_cast<int, int>(&ReachSet::compute), py::arg("from"), py::arg("to"));

    py::class_<SemanticReachSet, std::shared_ptr<SemanticReachSet>, ReachSet>(executors, "SemanticReachSet")
        .def(py::init<double, reach_flow::layers::propagation::PointMassParameters, collision::CollisionCheckerPtr,
                      double>(),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"))
        .def(py::init<double, reach_flow::layers::propagation::PointMassParameters, collision::CollisionCheckerPtr,
                      double, geometry::CurvilinearCoordinateSystemPtr>(),
             py::arg("dt"), py::arg("point_mass_parameters"), py::arg("collision_checker"),
             py::arg("initial_uncertainty"), py::arg("ccs"));
}
