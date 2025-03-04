#include "pybind_initializers.hpp"
#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

using namespace reach_flow::initializers;

using reach_flow::nodes::DynamicReachNode;

void export_initializers(py::module &module) {
    auto initializers = module.def_submodule("initializers", "Initializers for the reach set computation.");

    py::class_<NodeInitializer<DynamicReachNode>, std::shared_ptr<NodeInitializer<DynamicReachNode>>>(initializers,
                                                                                                      "NodeInitializer")
        .def(
            "initialize",
            [](NodeInitializer<DynamicReachNode> &self, size_t step, double x, double y, double v, double acc,
               double orientation) {
                self.initialize(State{step, x, y, v, acc, orientation});
            },
            py::arg("time_step"), py::arg("x_pos"), py::arg("y_pos"), py::arg("velocity"), py::arg("acceleration"),
            py::arg("orientation"));

    export_base_set_initializers(initializers);
}

void export_base_set_initializers(py::module &module) {
    auto base_set = module.def_submodule("base_set", "Initializers using base sets to represent sets.");

    py::class_<base_set::CartesianUncertaintyInitializer<DynamicReachNode>,
               std::shared_ptr<base_set::CartesianUncertaintyInitializer<DynamicReachNode>>,
               NodeInitializer<DynamicReachNode>>(base_set, "CartesianUncertaintyInitializer")
        .def(py::init<double, double, double, double>(), py::arg("x_pos_uncertainty"), py::arg("x_v_uncertainty"),
             py::arg("y_pos_uncertainty"), py::arg("y_v_uncertainty"));

    py::class_<base_set::CurvilinearUncertaintyInitializer<DynamicReachNode>,
               std::shared_ptr<base_set::CurvilinearUncertaintyInitializer<DynamicReachNode>>,
               NodeInitializer<DynamicReachNode>>(base_set, "CurvilinearUncertaintyInitializer")
        .def(py::init<std::shared_ptr<const geometry::CurvilinearCoordinateSystem>, double, double, double, double>(),
             py::arg("ccs"), py::arg("x_pos_uncertainty"), py::arg("x_v_uncertainty"), py::arg("y_pos_uncertainty"),
             py::arg("y_v_uncertainty"));
}
