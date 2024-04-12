#include "cr_reach_flow/hello.hpp"

#include "pybind.hpp"

PYBIND11_MODULE(cr_reach_flow_core, module) {
    module.doc() = "Pybind module for semantic reachable set.";

    module.def("hello", &reach_flow::hello);
}
