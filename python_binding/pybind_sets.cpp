#include "pybind_sets.hpp"

#include "cr_reach_flow/sets/polygon.hpp"

#include <pybind11/stl.h>

using namespace reach_flow;

void export_sets(py::module &module) {
    auto sets = module.def_submodule("sets", "Set representations for reachability analysis.");
    export_polygon(sets);
}

void export_polygon(py::module &module) {
    py::class_<Polygon, std::shared_ptr<Polygon>>(module, "Polygon")
        .def(py::init([](std::vector<std::tuple<double, double>> const &vertices) {
                 std::vector<Vertex> vertices_{};
                 vertices_.reserve(vertices.size());
                 std::transform(vertices.begin(), vertices.end(), std::back_inserter(vertices_),
                                [](std::tuple<double, double> const &vertex) {
                                    return Vertex{std::get<0>(vertex), std::get<1>(vertex)};
                                });
                 return Polygon{vertices_};
             }),
             py::arg("vertices"))
        .def(py::init<double, double, double, double>(), py::arg("x_min"), py::arg("y_min"), py::arg("x_max"),
             py::arg("y_max"))
        .def("vertices", [](Polygon const &polygon) {
            auto vertices_ = polygon.vertices();
            std::vector<std::tuple<double, double>> vertices{};
            vertices.reserve(vertices_.size());
            std::transform(vertices_.begin(), vertices_.end(), std::back_inserter(vertices),
                           [](Vertex const &vertex) { return std::make_tuple(vertex.x, vertex.y); });
            return vertices;
        })
        .def("bounding_box", &Polygon::bounding_box)
        .def("empty", &Polygon::empty)
        .def("convexify", &Polygon::convexify)
        .def("intersect_halfspace", &Polygon::intersect_halfspace, py::arg("a"), py::arg("b"), py::arg("c"))
        .def("minkowski_sum", &Polygon::minkowski_sum, py::arg("polygon_other"))
        .def("linear_mapping", &Polygon::linear_mapping, py::arg("a11"), py::arg("a12"), py::arg("a21"), py::arg("a22"))
        .def("bb_intersects", &Polygon::bb_intersects, py::arg("other"));
}
