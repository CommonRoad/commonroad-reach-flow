#include "pybind_nodes.hpp"

#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::nodes;

void export_nodes(py::module &module) {
    auto nodes = module.def_submodule("nodes", "Nodes for the reachability graph.");

    export_collision_reach_node(nodes);
    export_dynamic_reach_node(nodes);
    export_semantic_reach_node(nodes);
}

void export_collision_reach_node(py::module &module) {
    py::class_<CollisionReachNode, std::shared_ptr<CollisionReachNode>>(module, "CollisionReachNode")
        .def(py::init<reach_flow::sets::BaseSet, std::unordered_set<size_t>>(), py::arg("set"),
             py::arg("parent_ids") = std::unordered_set<size_t>{})
        .def_property("set", py::overload_cast<>(&CollisionReachNode::get_set),
                      [](CollisionReachNode &node, reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_property("parent_ids", &CollisionReachNode::get_parent_ids,
                      [](CollisionReachNode &node, std::unordered_set<size_t> &parent_ids) {
                          node.get_parent_ids() = parent_ids;
                      });
}

void export_dynamic_reach_node(py::module &module) {
    py::class_<DynamicReachNode, std::shared_ptr<DynamicReachNode>>(module, "DynamicReachNode")
        .def(py::init<std::optional<reach_flow::sets::BaseSet>, std::optional<std::unordered_set<size_t>>>(),
             py::arg("set") = std::nullopt, py::arg("parent_ids") = std::nullopt)
        .def_property("set", py::overload_cast<>(&DynamicReachNode::get_set),
                      [](DynamicReachNode &node, reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_property(
            "parent_ids", &DynamicReachNode::get_parent_ids,
            [](DynamicReachNode &node, std::unordered_set<size_t> &parent_ids) { node.get_parent_ids() = parent_ids; })
        .def_property("current_automaton_states", &DynamicReachNode::get_current_automaton_states,
                      [](DynamicReachNode &node, reach_flow::model_checking::StateSet &states) {
                          node.set_current_automaton_states(states);
                      });
}

void export_semantic_reach_node(py::module &module) {
    py::class_<SemanticReachNode, std::shared_ptr<SemanticReachNode>>(module, "SemanticReachNode")
        .def(py::init<reach_flow::sets::BaseSet, std::unordered_set<size_t>>(), py::arg("set"),
             py::arg("parent_ids") = std::unordered_set<size_t>{})
        .def_property("set", py::overload_cast<>(&SemanticReachNode::get_set),
                      [](SemanticReachNode &node, reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_property(
            "parent_ids", &SemanticReachNode::get_parent_ids,
            [](SemanticReachNode &node, std::unordered_set<size_t> &parent_ids) { node.get_parent_ids() = parent_ids; })
        .def_property("current_automaton_states", &SemanticReachNode::get_current_automaton_states,
                      [](SemanticReachNode &node, reach_flow::model_checking::StateSet &states) {
                          node.set_current_automaton_states(states);
                      });
}
