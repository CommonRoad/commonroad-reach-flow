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

#include <nanobind/stl/string.h>
#include <spdlog/spdlog.h>

#include <optional>

namespace nb = nanobind;

namespace {
std::optional<nb::module_> try_import(const char *name) {
    try {
        return nb::module_::import_(name);
    } catch (nb::python_error &e) {
        if (e.matches(nb::builtins()["ModuleNotFoundError"])) {
            const auto py_warn = nb::module_::import_("warnings");
            py_warn.attr("warn")(
                "The module '" + std::string(name) +
                "' is not found. Some signatures might be incorrect and some features may not work as expected.");
            return std::nullopt;
        }
        throw;
    }
}
} // namespace

NB_MODULE(cr_reach_flow_core, module) {
    // Set spdlog logging level to error to suppress warnings
    spdlog::set_level(spdlog::level::err);

    // Import the Python bindings of the collision checker, CLCS, and environment model
    // to ensure that the necessary types are bound
    try_import("commonroad_dc.pycrcc");
    try_import("commonroad_clcs.pycrccosy");
    try_import("crcpp");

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
