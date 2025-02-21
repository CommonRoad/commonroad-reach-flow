#include "pybind_sets.hpp"

#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/polygon.hpp"

#include <pybind11/stl.h>

#include <ranges>

using namespace reach_flow::sets;

void export_sets(py::module &module) {
    auto sets = module.def_submodule("sets", "Set representations for reachability analysis.");
    export_rectangle(sets);
    export_polygon(sets);
    export_base_set(sets);
}

void export_rectangle(py::module &module) {
    py::class_<Rectangle, std::shared_ptr<Rectangle>>(module, "Rectangle")
        .def(py::init<double, double, double, double>(), py::arg("x_min"), py::arg("y_min"), py::arg("x_max"),
             py::arg("y_max"))
        .def_readwrite("x_min", &Rectangle::x_min)
        .def_readwrite("y_min", &Rectangle::y_min)
        .def_readwrite("x_max", &Rectangle::x_max)
        .def_readwrite("y_max", &Rectangle::y_max)
        .def_property_readonly("bounds",
                               [](const Rectangle &rectangle) {
                                   return std::make_tuple(rectangle.x_min, rectangle.y_min, rectangle.x_max,
                                                          rectangle.y_max);
                               })
        .def_property_readonly("length", &Rectangle::length)
        .def_property_readonly("width", &Rectangle::width)
        .def_property_readonly("center",
                               [](const Rectangle &rectangle) {
                                   const auto &[x, y] = rectangle.center();
                                   return std::make_tuple(x, y);
                               })
        .def_property_readonly("diagonal", &Rectangle::diagonal)
        .def("__eq__", &Rectangle::operator==);
}

void export_polygon(py::module &module) {
    py::class_<Polygon, std::shared_ptr<Polygon>>(module, "Polygon")
        .def(py::init([](const std::vector<std::tuple<double, double>> &vertices) {
                 auto vertices_ = vertices | std::views::transform([](const auto &vertex) {
                                      return Vertex{std::get<0>(vertex), std::get<1>(vertex)};
                                  });
                 return Polygon{std::vector<Vertex>{vertices_.begin(), vertices_.end()}};
             }),
             py::arg("vertices"))
        .def(py::init<double, double, double, double>(), py::arg("x_min"), py::arg("y_min"), py::arg("x_max"),
             py::arg("y_max"))
        .def_property_readonly("vertices",
                               [](const Polygon &polygon) {
                                   auto vertices_ =
                                       polygon.vertices() | std::views::transform([](const Vertex &vertex) {
                                           return std::make_tuple(vertex.x, vertex.y);
                                       });
                                   return std::vector<std::tuple<double, double>>{vertices_.begin(), vertices_.end()};
                               })
        .def_property_readonly("bounding_box", &Polygon::bounding_box)
        .def_property_readonly("empty", &Polygon::empty)
        .def("convexify", &Polygon::convexify)
        .def("intersect_halfspace", &Polygon::intersect_halfspace, py::arg("a"), py::arg("b"), py::arg("c"))
        .def("minkowski_sum", &Polygon::minkowski_sum, py::arg("polygon_other"))
        .def("linear_mapping", &Polygon::linear_mapping, py::arg("a11"), py::arg("a12"), py::arg("a21"), py::arg("a22"))
        .def("bb_intersects", &Polygon::bb_intersects, py::arg("other"))
        .def("intersects", &Polygon::intersects, py::arg("other"))
        .def("contains", py::overload_cast<const Polygon &>(&Polygon::contains, py::const_), py::arg("other"))
        .def(
            "contains_point",
            [](const Polygon &polygon, const std::tuple<double, double> &point) {
                return polygon.contains(Vertex{std::get<0>(point), std::get<1>(point)});
            },
            py::arg("point"));
}

void export_base_set(py::module &module) {
    py::class_<BaseSet, std::shared_ptr<BaseSet>>(module, "BaseSet")
        .def(py::init<Polygon, Polygon>(), py::arg("polygon_lon"), py::arg("polygon_lat"))
        .def_property_readonly("lon_polygon", py::overload_cast<>(&BaseSet::lon_polygon))
        .def_property_readonly("lat_polygon", py::overload_cast<>(&BaseSet::lat_polygon))
        .def_property_readonly("position_rectangle", &BaseSet::position_rectangle)
        .def_property_readonly("p_lon_min", &BaseSet::p_lon_min)
        .def_property_readonly("p_lon_max", &BaseSet::p_lon_max)
        .def_property_readonly("v_lon_min", &BaseSet::v_lon_min)
        .def_property_readonly("v_lon_max", &BaseSet::v_lon_max)
        .def_property_readonly("p_lat_min", &BaseSet::p_lat_min)
        .def_property_readonly("p_lat_max", &BaseSet::p_lat_max)
        .def_property_readonly("v_lat_min", &BaseSet::v_lat_min)
        .def_property_readonly("v_lat_max", &BaseSet::v_lat_max)
        .def_property_readonly("empty", &BaseSet::empty)
        .def("intersects", &BaseSet::intersects, py::arg("other"))
        .def("contains", py::overload_cast<const BaseSet &>(&BaseSet::contains, py::const_), py::arg("other"))
        .def("contains_point", py::overload_cast<double, double, double, double>(&BaseSet::contains, py::const_),
             py::arg("p_lon"), py::arg("p_lat"), py::arg("v_lon"), py::arg("v_lat"))
        .def(
            "clamp_positions",
            [](BaseSet &base_set, double p_lon_min, double p_lat_min, double p_lon_max, double p_lat_max) {
                base_set.clamp_p_lon_min(p_lon_min);
                base_set.clamp_p_lat_min(p_lat_min);
                base_set.clamp_p_lon_max(p_lon_max);
                base_set.clamp_p_lat_max(p_lat_max);
            },
            py::arg("p_lon_min") = -std::numeric_limits<double>::infinity(),
            py::arg("p_lat_min") = -std::numeric_limits<double>::infinity(),
            py::arg("p_lon_max") = std::numeric_limits<double>::infinity(),
            py::arg("p_lat_max") = std::numeric_limits<double>::infinity())
        .def(
            "clamp_velocities",
            [](BaseSet &base_set, double v_lon_min, double v_lat_min, double v_lon_max, double v_lat_max) {
                base_set.clamp_v_lon_min(v_lon_min);
                base_set.clamp_v_lat_min(v_lat_min);
                base_set.clamp_v_lon_max(v_lon_max);
                base_set.clamp_v_lat_max(v_lat_max);
            },
            py::arg("v_lon_min") = -std::numeric_limits<double>::infinity(),
            py::arg("v_lat_min") = -std::numeric_limits<double>::infinity(),
            py::arg("v_lon_max") = std::numeric_limits<double>::infinity(),
            py::arg("v_lat_max") = std::numeric_limits<double>::infinity());
}
