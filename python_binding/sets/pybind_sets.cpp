#include "pybind_sets.hpp"

#include "cr_reach_flow/sets/base_set.hpp"
#include "cr_reach_flow/sets/polygon.hpp"

#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <ranges>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::sets;

void export_sets(nb::module_ &module) {
    auto sets = module.def_submodule("sets", "Set representations for reachability analysis.");
    export_rectangle(sets);
    export_polygon(sets);
    export_base_set(sets);
}

void export_rectangle(const nb::module_ &module) {
    nb::class_<Rectangle>(module, "Rectangle")
        .def(nb::init<double, double, double, double>(), "x_min"_a, "y_min"_a, "x_max"_a, "y_max"_a)
        .def_rw("x_min", &Rectangle::x_min)
        .def_rw("y_min", &Rectangle::y_min)
        .def_rw("x_max", &Rectangle::x_max)
        .def_rw("y_max", &Rectangle::y_max)
        .def_prop_ro("bounds",
                     [](const Rectangle &rectangle) {
                         return std::make_tuple(rectangle.x_min, rectangle.y_min, rectangle.x_max, rectangle.y_max);
                     })
        .def_prop_ro("length", &Rectangle::length)
        .def_prop_ro("width", &Rectangle::width)
        .def_prop_ro("center",
                     [](const Rectangle &rectangle) {
                         const auto &[x, y] = rectangle.center();
                         return std::make_tuple(x, y);
                     })
        .def_prop_ro("diagonal", &Rectangle::diagonal)
        .def("__eq__", &Rectangle::operator==);
}

void export_polygon(const nb::module_ &module) {
    nb::class_<ReachPolygon>(module, "ReachPolygon")
        .def(
            "__init__",
            [](ReachPolygon *self, const std::vector<std::tuple<double, double>> &vertices) {
                auto vertices_ = vertices | std::views::transform([](const auto &vertex) {
                                     return Vertex{std::get<0>(vertex), std::get<1>(vertex)};
                                 });
                new (self) ReachPolygon{std::vector<Vertex>{vertices_.begin(), vertices_.end()}};
            },
            "vertices"_a)
        .def(nb::init<double, double, double, double>(), "x_min"_a, "y_min"_a, "x_max"_a, "y_max"_a)
        .def_prop_ro("vertices",
                     [](const ReachPolygon &polygon) {
                         auto vertices_ = polygon.vertices() | std::views::transform([](const Vertex &vertex) {
                                              return std::make_tuple(vertex.x, vertex.y);
                                          });
                         return std::vector<std::tuple<double, double>>{vertices_.begin(), vertices_.end()};
                     })
        .def_prop_ro("bounding_box", &ReachPolygon::bounding_box)
        .def_prop_ro("empty", &ReachPolygon::empty)
        .def("convexify", &ReachPolygon::convexify)
        .def("intersect_halfspace", &ReachPolygon::intersect_halfspace, "a"_a, "b"_a, "c"_a)
        .def("minkowski_sum", &ReachPolygon::minkowski_sum, "polygon_other"_a)
        .def("linear_mapping", &ReachPolygon::linear_mapping, "a11"_a, "a12"_a, "a21"_a, "a22"_a)
        .def("bb_intersects", &ReachPolygon::bb_intersects, "other"_a)
        .def("intersects", &ReachPolygon::intersects, "other"_a)
        .def("contains", nb::overload_cast<const ReachPolygon &>(&ReachPolygon::contains, nb::const_), "other"_a)
        .def(
            "contains_point",
            [](const ReachPolygon &polygon, const std::tuple<double, double> &point) {
                return polygon.contains(Vertex{std::get<0>(point), std::get<1>(point)});
            },
            "point"_a);
}

void export_base_set(const nb::module_ &module) {
    nb::class_<BaseSet>(module, "BaseSet")
        .def(nb::init<ReachPolygon, ReachPolygon>(), "polygon_lon"_a, "polygon_lat"_a)
        .def_prop_ro("lon_polygon", nb::overload_cast<>(&BaseSet::lon_polygon))
        .def_prop_ro("lat_polygon", nb::overload_cast<>(&BaseSet::lat_polygon))
        .def_prop_ro("position_rectangle", &BaseSet::position_rectangle)
        .def_prop_ro("p_lon_min", &BaseSet::p_lon_min)
        .def_prop_ro("p_lon_max", &BaseSet::p_lon_max)
        .def_prop_ro("v_lon_min", &BaseSet::v_lon_min)
        .def_prop_ro("v_lon_max", &BaseSet::v_lon_max)
        .def_prop_ro("p_lat_min", &BaseSet::p_lat_min)
        .def_prop_ro("p_lat_max", &BaseSet::p_lat_max)
        .def_prop_ro("v_lat_min", &BaseSet::v_lat_min)
        .def_prop_ro("v_lat_max", &BaseSet::v_lat_max)
        .def_prop_ro("empty", &BaseSet::empty)
        .def("intersects", &BaseSet::intersects, "other"_a)
        .def("contains", nb::overload_cast<const BaseSet &>(&BaseSet::contains, nb::const_), "other"_a)
        .def("contains_point", nb::overload_cast<double, double, double, double>(&BaseSet::contains, nb::const_),
             "p_lon"_a, "p_lat"_a, "v_lon"_a, "v_lat"_a)
        .def(
            "clamp_positions",
            [](BaseSet &base_set, double p_lon_min, double p_lat_min, double p_lon_max, double p_lat_max) {
                base_set.clamp_p_lon_min(p_lon_min);
                base_set.clamp_p_lat_min(p_lat_min);
                base_set.clamp_p_lon_max(p_lon_max);
                base_set.clamp_p_lat_max(p_lat_max);
            },
            "p_lon_min"_a = -std::numeric_limits<double>::infinity(),
            "p_lat_min"_a = -std::numeric_limits<double>::infinity(),
            "p_lon_max"_a = std::numeric_limits<double>::infinity(),
            "p_lat_max"_a = std::numeric_limits<double>::infinity())
        .def(
            "clamp_velocities",
            [](BaseSet &base_set, double v_lon_min, double v_lat_min, double v_lon_max, double v_lat_max) {
                base_set.clamp_v_lon_min(v_lon_min);
                base_set.clamp_v_lat_min(v_lat_min);
                base_set.clamp_v_lon_max(v_lon_max);
                base_set.clamp_v_lat_max(v_lat_max);
            },
            "v_lon_min"_a = -std::numeric_limits<double>::infinity(),
            "v_lat_min"_a = -std::numeric_limits<double>::infinity(),
            "v_lon_max"_a = std::numeric_limits<double>::infinity(),
            "v_lat_max"_a = std::numeric_limits<double>::infinity());
}
