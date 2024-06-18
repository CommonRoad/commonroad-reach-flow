#include "pybind_reach_graph.hpp"

#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::reach_graph;

using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename T> void export_reach_graph(py::module &module, const char *name) {
    py::class_<ReachGraph<T>, std::shared_ptr<ReachGraph<T>>>(module, name)
        .def_property_readonly("num_nodes", &ReachGraph<T>::num_nodes)
        .def_property_readonly("initial_step", &ReachGraph<T>::get_initial_time_step)
        .def_property_readonly("final_step", &ReachGraph<T>::get_final_time_step)
        .def("__getitem__", py::overload_cast<typename ReachGraph<T>::Vertex>(&ReachGraph<T>::operator[], py::const_),
             py::arg("vertex"))
        .def(
            "__setitem__",
            [](ReachGraph<T> &self, ReachGraph<T>::Vertex vertex, std::pair<int, std::shared_ptr<T>> value) {
                self[vertex] = value;
            },
            py::arg("vertex"), py::arg("value"))
        .def("__delitem__", &ReachGraph<T>::remove_vertex, py::arg("vertex"))
        .def("remove_vertex", &ReachGraph<T>::remove_vertex, py::arg("vertex"))
        .def("get_nodes_at_step", &ReachGraph<T>::get_nodes_at_step, py::arg("time_step"))
        .def("get_vertices_at_step", &ReachGraph<T>::get_vertices_at_step, py::arg("time_step"))
        .def("get_predecessors", &ReachGraph<T>::get_predecessors, py::arg("vertex"))
        .def("get_successors", &ReachGraph<T>::get_successors, py::arg("vertex"))
        .def("num_predecessors", &ReachGraph<T>::num_predecessors, py::arg("vertex"))
        .def("num_successors", &ReachGraph<T>::num_successors, py::arg("vertex"));
}

void export_reach_graph(py::module &module) {
    auto reach_graph = module.def_submodule("reach_graph", "Classes representing reachability graphs.");

    export_reach_graph<CollisionReachNode>(reach_graph, "CollisionReachGraph");
    export_reach_graph<DynamicReachNode>(reach_graph, "DynamicReachGraph");
    export_reach_graph<SemanticReachNode>(reach_graph, "SemanticReachGraph");
}
