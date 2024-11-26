#include "pybind_regions.hpp"

#include "cr_reach_flow/layers/semantic/regions/region.hpp"

#include <pybind11/stl.h>

#include <ranges>

using namespace reach_flow::layers::semantic::regions;

void export_regions(py::module &module) {
    auto regions = module.def_submodule("regions", "Lanelet regions");

    py::class_<Region, std::shared_ptr<Region>>(regions, "Region")
        .def_property_readonly("lanelet_ids", &Region::get_lanelet_ids)
        .def_property_readonly("polygon", &Region::get_polygon);
}
