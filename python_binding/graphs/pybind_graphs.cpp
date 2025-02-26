#include "pybind_graphs.hpp"

#include "cr_reach_flow/graphs/component_graph.hpp"
#include "cr_reach_flow/graphs/reach_graph.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <pybind11/functional.h>
#include <pybind11/stl.h>

#include <type_traits>
#include <utility>

using namespace reach_flow::graphs;

using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename G, typename T> auto export_timed_graph(py::module &module, const char *name)
    requires(std::is_base_of_v<TimedGraphCRTP<G, T>, G>)
{
    using GVertex = typename G::Vertex;
    return py::class_<G, std::shared_ptr<G>>(module, name)
        .def_property_readonly("num_nodes", &G::num_nodes)
        .def_property_readonly("initial_step", &G::get_initial_time_step)
        .def_property_readonly("final_step", &G::get_final_time_step)
        .def(
            "__getitem__",
            [](const G &self, typename G::Vertex vertex) {
                const auto &timed_node = self[vertex];
                return std::make_tuple(timed_node.id, timed_node.time_step, timed_node.data);
            },
            py::arg("vertex"))
        .def(
            "__setitem__",
            [](G &self, typename G::Vertex vertex, std::tuple<unsigned long, int, T> value) {
                auto &[id, time_step, node] = value;
                self[vertex] = {.id = id, .time_step = time_step, .data = std::move(node)};
            },
            py::arg("vertex"), py::arg("value"))
        .def("__delitem__", &G::remove_vertex, py::arg("vertex"))
        .def("remove_vertex", &G::remove_vertex, py::arg("vertex"))
        .def("get_nodes_at_step", &G::get_nodes_at_step, py::arg("time_step"))
        .def("get_vertices_at_step", &G::get_vertices_at_step, py::arg("time_step"))
        .def("get_predecessors", &G::get_predecessors, py::arg("vertex"))
        .def("get_successors", &G::get_successors, py::arg("vertex"))
        .def("num_predecessors", &G::num_predecessors, py::arg("vertex"))
        .def("num_successors", &G::num_successors, py::arg("vertex"))
        .def(
            "shortest_path_cost",
            [](const G &self, std::vector<GVertex> sources, std::function<bool(const GVertex &)> goal_test,
               std::function<double(const GVertex &)> vertex_cost) {
                return self.shortest_path_cost(std::move(sources), std::move(goal_test), std::move(vertex_cost));
            },
            py::arg("sources"), py::arg("goal_test"), py::arg("vertex_cost"))
        .def(
            "shortest_path",
            [](const G &self, std::vector<GVertex> sources, std::function<bool(const GVertex &)> goal_test,
               std::function<double(const GVertex &)> vertex_cost,
               const std::unordered_map<GVertex, std::unordered_set<GVertex>> &ignored_edges) {
                return self.shortest_path(std::move(sources), std::move(goal_test), std::move(vertex_cost),
                                          ignored_edges);
            },
            py::arg("sources"), py::arg("goal_test"), py::arg("vertex_cost"),
            py::arg("ignored_edges") = std::unordered_map<GVertex, std::unordered_set<GVertex>>{})
        .def(
            "k_shortest_paths",
            [](const G &self, std::vector<GVertex> sources, const size_t num_paths,
               std::function<bool(const GVertex &)> goal_test, std::function<double(const GVertex &)> vertex_cost) {
                return self.k_shortest_paths(std::move(sources), num_paths, std::move(goal_test),
                                             std::move(vertex_cost));
            },
            py::arg("sources"), py::arg("num_paths"), py::arg("goal_test"), py::arg("vertex_cost"));
}

template <typename T> void export_reach_graph(py::module &module, const char *name) {
    export_timed_graph<ReachGraph<T>, std::shared_ptr<T>>(module, name)
        .def("filter_by_lon_trajectory", &ReachGraph<T>::filter_by_lon_trajectory, py::arg("lon_trajectory"));
}

template <typename T> void export_component_graph(py::module &module, const char *name) {
    export_timed_graph<ComponentGraph<T>, typename ComponentGraph<T>::ConnectedComponent>(module, name)
        .def(py::init<ReachGraph<T>>(), py::arg("reach_graph"))
        .def_property_readonly("reach_graph", &ComponentGraph<T>::get_reach_graph);
}

void export_reach_graph(py::module &module) {
    auto reach_graph = module.def_submodule("graphs", "Graphs related to reachability analysis.");

    export_reach_graph<CollisionReachNode>(reach_graph, "CollisionReachGraph");
    export_reach_graph<DynamicReachNode>(reach_graph, "DynamicReachGraph");
    export_reach_graph<SemanticReachNode>(reach_graph, "SemanticReachGraph");

    export_component_graph<CollisionReachNode>(reach_graph, "CollisionComponentGraph");
    export_component_graph<DynamicReachNode>(reach_graph, "DynamicComponentGraph");
    export_component_graph<SemanticReachNode>(reach_graph, "SemanticComponentGraph");
}
