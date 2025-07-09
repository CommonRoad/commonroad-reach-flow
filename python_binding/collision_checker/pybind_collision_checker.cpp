#include "pybind_collision_checker.hpp"

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include <nanobind/eigen/dense.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::collision_checker;

void export_collision_checker(nb::module_ &module) {
    const auto collision_checker = module.def_submodule(
        "collision_checker", "Utility classes for handling the collision checker of commonroad-drivability-checker.");

    nb::class_<CollisionCheckerFactory>(collision_checker, "CollisionCheckerFactory")
        .def(nb::init<double, int>(), "inflation_radius"_a, "num_threads"_a = 4)
        .def("create_cartesian_collision_checker", &CollisionCheckerFactory::create_cartesian_collision_checker,
             "vec_polylines_static"_a, "map_step_to_vec_polylines_dynamic"_a)
        .def("create_curvilinear_collision_checker", &CollisionCheckerFactory::create_curvilinear_collision_checker,
             "vec_polylines_static"_a, "map_step_to_vec_polylines_dynamic"_a, "CLCS"_a)
        .def("create_rasterized_curvilinear_collision_checker",
             &CollisionCheckerFactory::create_rasterized_curvilinear_collision_checker, "vec_polylines_static"_a,
             "map_step_to_vec_polylines_dynamic"_a, "CLCS"_a, "rasterize_exclude_static"_a = true);
}
