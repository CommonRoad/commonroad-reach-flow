#include "pybind.hpp"
#include "collision_checker/pybind_collision_checker.hpp"
#include "driving_corridor/pybind_driving_corridor.hpp"
#include "executors/pybind_executors.hpp"
#include "graphs/pybind_graphs.hpp"
#include "initializers/pybind_initializers.hpp"
#include "layers/pybind_layers.hpp"
#include "model_checking/pybind_model_checking.hpp"
#include "nodes/pybind_nodes.hpp"
#include "post_processors/pybind_post_processors.hpp"
#include "regions/pybind_regions.hpp"
#include "sets/pybind_sets.hpp"

PYBIND11_MODULE(cr_reach_flow_core, module) {
    // Import the Python bindings of the collision checker to ensure that the necessary types are bound
    py::module_::import("commonroad_dc.pycrcc");
    py::module_::import("commonroad_dc.pycrccosy");

    module.doc() = "C++ extension for commonroad-reach-flow.";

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
