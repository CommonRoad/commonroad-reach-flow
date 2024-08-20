#include "pybind_collision_checker.hpp"

#include "helper/cc_wrappers.hpp"

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include <pybind11/eigen.h>
#include <pybind11/stl.h>

using namespace reach_flow::collision_checker;

void export_collision_checker(py::module &module) {
    auto collision_checker = module.def_submodule(
        "collision_checker", "Utility classes for handling the collision checker of commonroad-drivability-checker.");

    py::class_<CLCSWrapper>(collision_checker, "CLCS")
        .def(py::init([](const geometry::EigenPolyline &reference_path) {
                 return CLCSWrapper{std::make_shared<geometry::CurvilinearCoordinateSystem>(reference_path)};
             }),
             py::arg("reference_path"));

    py::class_<CCWrapper>(collision_checker, "CCWrapper");

    py::class_<CollisionCheckerFactory, std::shared_ptr<CollisionCheckerFactory>>(collision_checker,
                                                                                  "CollisionCheckerFactory")
        .def(py::init<double, int>(), py::arg("inflation_radius"), py::arg("num_threads") = 4)
        .def("create_cartesian_collision_checker", &CollisionCheckerFactory::create_cartesian_collision_checker,
             py::arg("vec_polylines_static"), py::arg("map_step_to_vec_polylines_dynamic"))
        .def(
            "create_curvilinear_collision_checker",
            [](CollisionCheckerFactory &self, const std::vector<geometry::EigenPolyline> &vec_polylines_static,
               const std::map<int, std::vector<geometry::EigenPolyline>> &map_step_to_vec_polylines_dynamic,
               const CLCSWrapper &CLCS) {
                return CCWrapper{self.create_curvilinear_collision_checker(
                    vec_polylines_static, map_step_to_vec_polylines_dynamic, CLCS.inner)};
            },
            py::arg("vec_polylines_static"), py::arg("map_step_to_vec_polylines_dynamic"), py::arg("CLCS"))
        .def(
            "create_rasterized_curvilinear_collision_checker",
            [](CollisionCheckerFactory &self, const std::vector<geometry::EigenPolyline> &vec_polylines_static,
               const std::map<int, std::vector<geometry::EigenPolyline>> &map_step_to_vec_polylines_dynamic,
               const CLCSWrapper &CLCS, bool rasterize_exclude_static) {
                return CCWrapper{self.create_rasterized_curvilinear_collision_checker(
                    vec_polylines_static, map_step_to_vec_polylines_dynamic, CLCS.inner, rasterize_exclude_static)};
            },
            py::arg("vec_polylines_static"), py::arg("map_step_to_vec_polylines_dynamic"), py::arg("CLCS"),
            py::arg("rasterize_exclude_static") = true);
}
