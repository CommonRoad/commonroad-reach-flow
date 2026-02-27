#include "pybind_nodes.hpp"

#include "../helper/automaton_states.hpp"

#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <nanobind/stl/optional.h>
#include <nanobind/stl/set.h>
#include <nanobind/stl/unordered_set.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::nodes;

void export_nodes(nb::module_ &module) {
    const auto nodes = module.def_submodule("nodes", "Nodes for the reachability graph.");

    export_collision_reach_node(nodes);
    export_dynamic_reach_node(nodes);
    export_semantic_reach_node(nodes);
}

void export_collision_reach_node(const nb::module_ &module) {
    nb::class_<CollisionReachNode>(module, "CollisionReachNode")
        .def(nb::init<reach_flow::sets::BaseSet, std::unordered_set<size_t>>(), "set"_a,
             "parent_ids"_a = std::unordered_set<size_t>{})
        .def_prop_rw("set", nb::overload_cast<>(&CollisionReachNode::get_set),
                     [](CollisionReachNode &node, const reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_prop_rw("parent_ids", &CollisionReachNode::get_parent_ids,
                     [](CollisionReachNode &node, const std::unordered_set<size_t> &parent_ids) {
                         node.get_parent_ids() = parent_ids;
                     });
}

void export_dynamic_reach_node(const nb::module_ &module) {
    nb::class_<DynamicReachNode>(module, "DynamicReachNode")
        .def(nb::init<std::optional<reach_flow::sets::BaseSet>, std::optional<std::unordered_set<size_t>>>(),
             "set"_a = nb::none(), "parent_ids"_a = nb::none())
        .def_prop_rw("set", nb::overload_cast<>(&DynamicReachNode::get_set),
                     [](DynamicReachNode &node, const reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_prop_rw("parent_ids", &DynamicReachNode::get_parent_ids,
                     [](DynamicReachNode &node, const std::unordered_set<size_t> &parent_ids) {
                         node.get_parent_ids() = parent_ids;
                     })
        .def_prop_rw(
            "current_automaton_states",
            [](const DynamicReachNode &node) {
                return pybind_helper::state_set_to_python(node.get_current_automaton_states());
            },
            [](DynamicReachNode &node, const std::set<nb::tuple> &py_states) {
                node.set_current_automaton_states(pybind_helper::state_set_from_python(py_states));
            });
}

void export_semantic_reach_node(const nb::module_ &module) {
    nb::class_<SemanticReachNode>(module, "SemanticReachNode")
        .def(nb::init<reach_flow::sets::BaseSet, std::unordered_set<size_t>>(), "set"_a,
             "parent_ids"_a = std::unordered_set<size_t>{})
        .def_prop_rw("set", nb::overload_cast<>(&SemanticReachNode::get_set),
                     [](SemanticReachNode &node, const reach_flow::sets::BaseSet &set) { node.get_set() = set; })
        .def_prop_rw("parent_ids", &SemanticReachNode::get_parent_ids,
                     [](SemanticReachNode &node, const std::unordered_set<size_t> &parent_ids) {
                         node.get_parent_ids() = parent_ids;
                     })
        .def_prop_rw(
            "current_automaton_states",
            [](const DynamicReachNode &node) {
                return pybind_helper::state_set_to_python(node.get_current_automaton_states());
            },
            [](DynamicReachNode &node, const std::set<nb::tuple> &py_states) {
                node.set_current_automaton_states(pybind_helper::state_set_from_python(py_states));
            });
}
