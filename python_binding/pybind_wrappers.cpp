#include "pybind_wrappers.hpp"

#include "wrappers/collision_checker.hpp"
#include "wrappers/curvilinear_coordinate_system.hpp"

#include <pybind11/eigen.h>
#include <pybind11/stl.h>

void export_wrappers(py::module &module) {
    auto wrappers = module.def_submodule("wrappers", "Wrappers for opaque C++ classes");

    // create an opaque bindings for drivability checker types
    // FIXME: This is a workaround, since the Python bindings of the drivability checker do not work with ours.
    // I assume it is because of different C++ standards.
    // However, as a positive side effect, this avoids the issue of dealing with incompatible objects that were created
    // with a different version of the drivability checker.

    py::class_<CollisionCheckerWrapper>(wrappers, "CollisionChecker");

    py::class_<CurvilinearCoordinateSystemWrapper>(wrappers, "CurvilinearCoordinateSystem")
        .def(py::init([](const geometry::EigenPolyline &reference_path, double default_projection_domain_limit,
                         double eps, double eps2) {
            return CurvilinearCoordinateSystemWrapper{std::make_shared<geometry::CurvilinearCoordinateSystem>(
                reference_path, default_projection_domain_limit, eps, eps2)};
        }), py::arg("reference_path"), py::arg("default_projection_domain_limit") = 20.0, py::arg("eps") = 0.1,
              py::arg("eps2") = 1e-4);
}
