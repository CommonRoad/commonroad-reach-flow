#include "pybind.hpp"
#include "pybind_collision_checker.hpp"
#include "pybind_executors.hpp"
#include "pybind_layers.hpp"
#include "pybind_nodes.hpp"
#include "pybind_sets.hpp"
#include "pybind_wrappers.hpp"

#include "cr_reach_flow/hello.hpp"

PYBIND11_MODULE(cr_reach_flow_core, module) {
    module.doc() = "C++ extension for commonroad-reach-flow.";

    module.def("hello", &reach_flow::hello);

    export_wrappers(module);
    export_sets(module);
    export_collision_checker(module);
    export_nodes(module);
    export_executors(module);
    export_layers(module);
}
