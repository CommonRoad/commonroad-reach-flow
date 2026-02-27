#include "pybind_regions.hpp"

#include "cr_reach_flow/layers/semantic/regions/region.hpp"

#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_set.h>
#include <nanobind/stl/vector.h>

#include <ranges>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::layers::semantic::regions;

void export_regions(nb::module_ &module) {
    const auto regions = module.def_submodule("regions", "Lanelet regions");

    nb::class_<Region>(regions, "Region")
        .def_prop_ro("lanelet_ids", &Region::get_lanelet_ids)
        .def_prop_ro("vertices", [](const Region &self) {
            auto vertices = self.get_polygon().outer() | std::views::transform([](const auto &vertex) {
                                return std::make_tuple(vertex.x(), vertex.y());
                            });
            return std::vector<std::tuple<double, double>>{vertices.begin(), vertices.end()};
        });
}
