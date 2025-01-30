#include "pybind_reach_graph.hpp"

#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/reach_graph/component_graph.hpp"
#include "cr_reach_flow/reach_graph/reach_graph.hpp"

#include <pybind11/stl.h>

#include <type_traits>

using namespace reach_flow::reach_graph;

using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename G, typename T> auto export_timed_graph(py::module &module, const char *name)
    requires(std::is_base_of_v<TimedGraphCRTP<G, T>, G>)
{
    return py::class_<G, std::shared_ptr<G>>(module, name)
        .def_property_readonly("num_nodes", &G::num_nodes)
        .def_property_readonly("initial_step", &G::get_initial_time_step)
        .def_property_readonly("final_step", &G::get_final_time_step)
        .def("__getitem__", py::overload_cast<const typename G::Vertex &>(&G::operator[], py::const_),
             py::arg("vertex"))
        .def(
            "__setitem__",
            [](G &self, typename G::Vertex vertex, std::pair<int, T> value) { self[vertex] = std::move(value); },
            py::arg("vertex"), py::arg("value"))
        .def("__delitem__", &G::remove_vertex, py::arg("vertex"))
        .def("remove_vertex", &G::remove_vertex, py::arg("vertex"))
        .def("get_nodes_at_step", &G::get_nodes_at_step, py::arg("time_step"))
        .def("get_vertices_at_step", &G::get_vertices_at_step, py::arg("time_step"))
        .def("get_predecessors", &G::get_predecessors, py::arg("vertex"))
        .def("get_successors", &G::get_successors, py::arg("vertex"))
        .def("num_predecessors", &G::num_predecessors, py::arg("vertex"))
        .def("num_successors", &G::num_successors, py::arg("vertex"));
}

template <typename T> void export_reach_graph(py::module &module, const char *name) {
    export_timed_graph<ReachGraph<T>, std::shared_ptr<T>>(module, name);
}

template <typename T> void export_component_graph(py::module &module, const char *name) {
    export_timed_graph<ComponentGraph<T>, typename ComponentGraph<T>::ReachGraphVertexSet>(module, name)
        .def(py::init<ReachGraph<T>>(), py::arg("reach_graph"));
}

void export_reach_graph(py::module &module) {
    auto reach_graph = module.def_submodule("reach_graph", "Classes representing reachability graphs.");

    export_reach_graph<CollisionReachNode>(reach_graph, "CollisionReachGraph");
    export_reach_graph<DynamicReachNode>(reach_graph, "DynamicReachGraph");
    export_reach_graph<SemanticReachNode>(reach_graph, "SemanticReachGraph");

    export_component_graph<CollisionReachNode>(reach_graph, "CollisionComponentGraph");
    export_component_graph<DynamicReachNode>(reach_graph, "DynamicComponentGraph");
    export_component_graph<SemanticReachNode>(reach_graph, "SemanticComponentGraph");
}
