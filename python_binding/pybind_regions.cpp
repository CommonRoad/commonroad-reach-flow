#include "pybind_regions.hpp"

#include "cr_reach_flow/layers/semantic/regions/region.hpp"

#include <pybind11/stl.h>

#include <ranges>

using namespace reach_flow::layers::semantic::regions;

void export_regions(py::module &module) {
    auto regions = module.def_submodule("regions", "Lanelet regions");

    py::class_<Region, std::shared_ptr<Region>>(regions, "Region")
        .def_property_readonly("lanelet_ids", &Region::get_lanelet_ids)
        .def_property_readonly("vertices", [](const Region &region) {
            auto region_vertices = region.vertices();
            auto tuple_vertices = region_vertices | std::views::transform([](const auto &vertex) {
                                      return std::make_tuple(vertex.x, vertex.y);
                                  });
            return std::vector<std::tuple<double, double>>{tuple_vertices.begin(), tuple_vertices.end()};
        });
}
