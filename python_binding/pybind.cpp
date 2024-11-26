#include "pybind.hpp"

#include "pybind_collision_checker.hpp"
#include "pybind_driving_corridor.hpp"
#include "pybind_executors.hpp"
#include "pybind_initializers.hpp"
#include "pybind_layers.hpp"
#include "pybind_model_checking.hpp"
#include "pybind_nodes.hpp"
#include "pybind_post_processors.hpp"
#include "pybind_reach_graph.hpp"
#include "pybind_regions.hpp"
#include "pybind_sets.hpp"

#include "cr_reach_flow/hello.hpp"

PYBIND11_MODULE(cr_reach_flow_core, module) {
    // Import the Python bindings of the collision checker to ensure that the necessary types are bound
    py::module_::import("commonroad_dc.pycrcc");
    py::module_::import("commonroad_dc.pycrccosy");

    module.doc() = "C++ extension for commonroad-reach-flow.";

    module.def("hello", &reach_flow::hello);

    export_sets(module);
    export_regions(module);
    export_collision_checker(module);
    export_model_checking(module);
    export_nodes(module);
    export_reach_graph(module);
    export_initializers(module);
    export_driving_corridor(module);
    export_layers(module);
    export_post_processors(module);
    export_executors(module);
}
