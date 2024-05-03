#include "pybind_layers.hpp"

#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

using namespace reach_flow::layers;

void export_layers(py::module &module) {
    auto layers = module.def_submodule("layers", "Computation layers for reachability analysis.");
    export_propagation(layers);
    export_meta(layers);
}

void export_propagation(py::module &module) {
    auto propagation = module.def_submodule("propagation", "Propagation layers to progress time.");

    py::class_<propagation::PointMassParameters>(propagation, "PointMassParameters")
        .def(py::init<>())
        .def_readwrite("a_lon_min", &propagation::PointMassParameters::a_lon_min)
        .def_readwrite("a_lon_max", &propagation::PointMassParameters::a_lon_max)
        .def_readwrite("a_lat_min", &propagation::PointMassParameters::a_lat_min)
        .def_readwrite("a_lat_max", &propagation::PointMassParameters::a_lat_max)
        .def_readwrite("v_lon_min", &propagation::PointMassParameters::v_lon_min)
        .def_readwrite("v_lon_max", &propagation::PointMassParameters::v_lon_max)
        .def_readwrite("v_lat_min", &propagation::PointMassParameters::v_lat_min)
        .def_readwrite("v_lat_max", &propagation::PointMassParameters::v_lat_max);
}

void export_meta(py::module &module) {
    auto meta = module.def_submodule("meta", "Meta layers that combine other layers.");

    //    py::class_<meta::Sequential<reach_flow::sets::BaseSet>>(meta, "Sequential")
}
