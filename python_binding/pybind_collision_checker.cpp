#include "pybind_collision_checker.hpp"

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include <pybind11/eigen.h>
#include <pybind11/stl.h>

using namespace reach_flow::collision_checker;

void export_collision_checker(py::module &m) {
    auto collision_checker = m.def_submodule(
        "collision_checker", "Utility classes for handling the collision checker of commonroad-drivability-checker.");

    // Import the Python bindings of the collision checker to ensure that the necessary types are bound
    py::module_::import("commonroad_dc.pycrcc");
    py::module_::import("commonroad_dc.pycrccosy");

    py::class_<CollisionCheckerFactory, std::shared_ptr<CollisionCheckerFactory>>(collision_checker,
                                                                                  "CollisionCheckerFactory")
        .def(py::init<double, int>(), py::arg("inflation_radius"), py::arg("num_threads") = 4)
        .def("create_cartesian_collision_checker", &CollisionCheckerFactory::create_cartesian_collision_checker,
             py::arg("vec_polylines_static"), py::arg("map_step_to_vec_polylines_dynamic"))
        .def("create_curvilinear_collision_checker", &CollisionCheckerFactory::create_curvilinear_collision_checker,
             py::arg("vec_polylines_static"), py::arg("map_step_to_vec_polylines_dynamic"), py::arg("CLCS"))
        .def("create_rasterized_curvilinear_collision_checker",
             &CollisionCheckerFactory::create_rasterized_curvilinear_collision_checker, py::arg("vec_polylines_static"),
             py::arg("map_step_to_vec_polylines_dynamic"), py::arg("CLCS"), py::arg("rasterize_exclude_static") = true);
}
