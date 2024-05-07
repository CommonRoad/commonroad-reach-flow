#include "pybind_nodes.hpp"

#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::nodes;

void export_nodes(py::module &module) {
    auto nodes = module.def_submodule("nodes", "Nodes for the reachability graph.");

    export_semantic_reach_node(nodes);
}

void export_semantic_reach_node(py::module &module) {
    py::class_<SemanticReachNode, std::shared_ptr<SemanticReachNode>>(module, "SemanticReachNode")
        .def(py::init<reach_flow::sets::BaseSet, std::unordered_set<size_t>>(), py::arg("set"),
             py::arg("parent_ids") = std::unordered_set<size_t>{})
        .def_property("set", &SemanticReachNode::get_set,
                      [](SemanticReachNode &node, reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_property("parent_ids", &SemanticReachNode::get_parent_ids,
                      [](SemanticReachNode &node, std::unordered_set<size_t> &parent_ids) {
                          node.get_parent_ids() = parent_ids;
                      });
}
