#include "pybind_initializers.hpp"
#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <nanobind/stl/shared_ptr.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::initializers;

using reach_flow::nodes::DynamicReachNode;

void export_initializers(nb::module_ &module) {
    auto initializers = module.def_submodule("initializers", "Initializers for the reach set computation.");

    nb::class_<NodeInitializer<DynamicReachNode>>(initializers, "NodeInitializer")
        .def(
            "initialize",
            [](NodeInitializer<DynamicReachNode> &self, size_t step, double x, double y, double v, double acc,
               double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            "time_step"_a, "x_pos"_a, "y_pos"_a, "velocity"_a, "acceleration"_a, "orientation"_a);

    export_base_set_initializers(initializers);
}

void export_base_set_initializers(nb::module_ &module) {
    const auto base_set = module.def_submodule("base_set", "Initializers using base sets to represent sets.");

    nb::class_<base_set::CartesianUncertaintyInitializer<DynamicReachNode>, NodeInitializer<DynamicReachNode>>(
        base_set, "CartesianUncertaintyInitializer")
        .def(nb::init<double, double, double, double>(), "x_pos_uncertainty"_a, "x_v_uncertainty"_a,
             "y_pos_uncertainty"_a, "y_v_uncertainty"_a);

    nb::class_<base_set::CurvilinearUncertaintyInitializer<DynamicReachNode>, NodeInitializer<DynamicReachNode>>(
        base_set, "CurvilinearUncertaintyInitializer")
        .def(nb::init<std::shared_ptr<const geometry::CurvilinearCoordinateSystem>, double, double, double, double>(),
             "ccs"_a, "x_pos_uncertainty"_a, "x_v_uncertainty"_a, "y_pos_uncertainty"_a, "y_v_uncertainty"_a);
}
