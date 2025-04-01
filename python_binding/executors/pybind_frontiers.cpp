#include "pybind_frontiers.hpp"

#include "cr_reach_flow/executors/frontiers/frontier_factory.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/concepts/semantic_splittable.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

using namespace reach_flow::executors::frontiers;

using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename T> auto export_frontier(py::module &module, const char *name) {
    return py::class_<Frontier<T>, std::shared_ptr<Frontier<T>>>(module, name)
        .def_property_readonly("size", &Frontier<T>::size);
}

template <typename T> auto export_frontier_factory(py::module &module, const char *name) {
    auto factory = py::class_<FrontierFactory<T>>(module, name);
    factory.def_static("make_breadth_first_search_frontier", &FrontierFactory<T>::make_breadth_first_search_frontier)
        .def_static("make_speedy_search_frontier", &FrontierFactory<T>::template make_speedy_search_frontier<double>,
                    py::arg("drivability_cost"))
        .def_static("make_uniform_cost_search_frontier", &FrontierFactory<T>::make_uniform_cost_search_frontier,
                    py::arg("drivability_cost"))
        .def_static("make_a_star_search_frontier", &FrontierFactory<T>::make_a_star_search_frontier,
                    py::arg("drivability_cost"), py::arg("drivability_heuristic"))
        .def_static("make_greedy_best_first_search_frontier",
                    &FrontierFactory<T>::template make_greedy_best_first_search_frontier<double>,
                    py::arg("drivability_heuristic"));
    if constexpr (reach_flow::nodes::concepts::SemanticSplittable<T>) {
        factory.def_static("make_min_violation_speedy_search_frontier",
                           &FrontierFactory<T>::template make_min_violation_speedy_search_frontier<double>,
                           py::arg("drivability_cost"), py::arg("automaton"), py::arg("final_time_step"));
    }

    return factory;
}

void export_frontiers(py::module &module) {
    auto frontiers = module.def_submodule("frontiers", "Frontiers for reachability analysis.");

    export_frontier<DynamicReachNode>(frontiers, "DynamicFrontier");
    export_frontier<CollisionReachNode>(frontiers, "CollisionFrontier");
    export_frontier<SemanticReachNode>(frontiers, "SemanticFrontier");

    export_frontier_factory<DynamicReachNode>(frontiers, "DynamicFrontierFactory");
    export_frontier_factory<CollisionReachNode>(frontiers, "CollisionFrontierFactory");
    export_frontier_factory<SemanticReachNode>(frontiers, "SemanticFrontierFactory");
}
