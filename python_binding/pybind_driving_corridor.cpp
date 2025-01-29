#include "pybind_driving_corridor.hpp"

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/driving_corridor/filtering_driving_corridor_extractor.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/reach_node_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/utility_factory.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <commonroad_cpp/geometry/circle.h>

#include <pybind11/stl.h>

using namespace reach_flow::driving_corridor;

using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::reach_graph::ReachGraph;

template <typename T> void export_driving_corridor(py::module &module, const char *name) {
    py::class_<DrivingCorridor<T>, std::shared_ptr<DrivingCorridor<T>>>(module, name)
        .def(py::init<ReachGraph<T>>(), py::arg("reach_graph"))
        .def_property_readonly("reach_graph", &DrivingCorridor<T>::get_reach_graph)
        .def("get_nodes_at_step", &DrivingCorridor<T>::get_nodes_at_step, py::arg("time_step"));
}

template <typename D, typename T> void export_driving_corridor_extractor(py::module &module, const char *name) {
    py::class_<D, std::shared_ptr<D>>(module, name)
        .def(py::init<std::optional<
                 std::shared_ptr<utility_heuristic::connected_component::ConnectedComponentUtility<T, double>>>>(),
             py::arg("utility_heuristic") = std::nullopt)
        .def(
            "extract",
            [](D &self, const ReachGraph<T> &reach_graph,
               const std::optional<std::pair<std::pair<double, double>, double>> &goal_circle, int max_corridors) {
                std::shared_ptr<Circle> circle = nullptr;
                if (goal_circle.has_value()) {
                    circle = std::make_shared<Circle>(goal_circle.value().second);
                    circle->setCenter(goal_circle.value().first.first, goal_circle.value().first.second);
                }
                return self.extract(reach_graph, circle, max_corridors);
            },
            py::arg("reach_graph"), py::arg("goal_circle") = std::nullopt,
            py::arg("max_corridors") = std::numeric_limits<int>::max())
        .def("extract_lateral", &D::extract_lateral, py::arg("driving_corridor"), py::arg("lon_trajectory"),
             py::arg("max_corridors") = std::numeric_limits<int>::max());
}

template <typename T> void export_regular_driving_corridor_extractor(py::module &module, const char *name) {
    export_driving_corridor_extractor<DrivingCorridorExtractor<T, double>, T>(module, name);
}

template <typename T> void export_filtering_driving_corridor_extractor(py::module &module, const char *name) {
    export_driving_corridor_extractor<FilteringDrivingCorridorExtractor<T, double>, T>(module, name);
}

void export_driving_corridor(py::module &module) {
    auto driving_corridor =
        module.def_submodule("driving_corridor", "Classes related to driving corridors and their extraction.");

    export_utility_heuristic(driving_corridor);

    export_driving_corridor<CollisionReachNode>(driving_corridor, "CollisionDrivingCorridor");
    export_driving_corridor<DynamicReachNode>(driving_corridor, "DynamicDrivingCorridor");
    export_driving_corridor<SemanticReachNode>(driving_corridor, "SemanticDrivingCorridor");

    export_regular_driving_corridor_extractor<CollisionReachNode>(driving_corridor,
                                                                  "CollisionDrivingCorridorExtractor");
    export_regular_driving_corridor_extractor<DynamicReachNode>(driving_corridor, "DynamicDrivingCorridorExtractor");
    export_regular_driving_corridor_extractor<SemanticReachNode>(driving_corridor, "SemanticDrivingCorridorExtractor");

    export_filtering_driving_corridor_extractor<CollisionReachNode>(driving_corridor,
                                                                    "CollisionFilteringDrivingCorridorExtractor");
    export_filtering_driving_corridor_extractor<DynamicReachNode>(driving_corridor,
                                                                  "DynamicFilteringDrivingCorridorExtractor");
    export_filtering_driving_corridor_extractor<SemanticReachNode>(driving_corridor,
                                                                   "SemanticFilteringDrivingCorridorExtractor");
}

template <typename T> void export_reach_node_utility(py::module &module, const char *name) {
    py::class_<utility_heuristic::reach_node::ReachNodeUtility<T>,
               std::shared_ptr<utility_heuristic::reach_node::ReachNodeUtility<T>>>(module, name)
        .def("compute_utility", &utility_heuristic::reach_node::ReachNodeUtility<T>::compute_utility,
             py::arg("reach_node"), py::arg("time_step"));
}

template <typename T, std::totally_ordered U>
void export_connected_component_utility(py::module &module, const char *name) {
    py::class_<utility_heuristic::connected_component::ConnectedComponentUtility<T, U>,
               std::shared_ptr<utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>>(module, name)
        .def("compute_utility",
             &utility_heuristic::connected_component::ConnectedComponentUtility<T, U>::compute_utility,
             py::arg("conn_comp"), py::arg("time_step"));
}

template <typename T> void export_utility_factory(py::module &module, const char *name) {
    py::class_<utility_heuristic::UtilityFactory<T>, std::shared_ptr<utility_heuristic::UtilityFactory<T>>>(module,
                                                                                                            name)
        .def(py::init([](std::optional<ReachGraph<T>> reach_graph_prev_cycle, std::optional<int> time_step_offset) {
                 if (reach_graph_prev_cycle.has_value()) {
                     if (time_step_offset.has_value()) {
                         return utility_heuristic::UtilityFactory<T>{
                             std::make_shared<utility_heuristic::ReachSetPredictor<T>>(
                                 std::move(reach_graph_prev_cycle.value()), time_step_offset.value())};
                     }
                     return utility_heuristic::UtilityFactory<T>{
                         std::make_shared<utility_heuristic::ReachSetPredictor<T>>(reach_graph_prev_cycle.value())};
                 }
                 return utility_heuristic::UtilityFactory<T>{};
             }),
             py::arg("reach_graph_prev_cycle") = std::nullopt, py::arg("time_step_offset") = std::nullopt)
        .def_static("make_area_utility", &utility_heuristic::UtilityFactory<T>::make_area_utility)
        .def_static("make_cached_utility", &utility_heuristic::UtilityFactory<T>::make_cached_utility, py::arg("inner"))
        .def("make_predictive_utility",
             py::overload_cast<std::shared_ptr<utility_heuristic::reach_node::ReachNodeUtility<T>>, double>(
                 &utility_heuristic::UtilityFactory<T>::make_predictive_utility, py::const_),
             py::arg("inner"), py::arg("future_weight") = 0.5)
        .def_static("make_sum_utility", &utility_heuristic::UtilityFactory<T>::make_sum_utility,
                    py::arg("reach_node_utility"))
        .def_static("make_neg_exp_sum_utility", &utility_heuristic::UtilityFactory<T>::make_neg_exp_sum_utility,
                    py::arg("reach_node_utility"))
        .def_static("make_weighted_mean_utility", &utility_heuristic::UtilityFactory<T>::make_weighted_mean_utility,
                    py::arg("reach_node_utility"));
}

void export_utility_heuristic(py::module &module) {
    auto utility_heuristic = module.def_submodule("utility_heuristic", "Utility heuristics for driving corridors.");

    export_reach_node_utility<CollisionReachNode>(utility_heuristic, "CollisionReachNodeUtility");
    export_reach_node_utility<DynamicReachNode>(utility_heuristic, "DynamicReachNodeUtility");
    export_reach_node_utility<SemanticReachNode>(utility_heuristic, "SemanticReachNodeUtility");

    export_connected_component_utility<CollisionReachNode, double>(utility_heuristic, "CollisionDrivabilityUtility");
    export_connected_component_utility<DynamicReachNode, double>(utility_heuristic, "DynamicDrivabilityUtility");
    export_connected_component_utility<SemanticReachNode, double>(utility_heuristic, "SemanticDrivabilityUtility");

    export_utility_factory<CollisionReachNode>(utility_heuristic, "CollisionUtilityFactory");
    export_utility_factory<DynamicReachNode>(utility_heuristic, "DynamicUtilityFactory");
    export_utility_factory<SemanticReachNode>(utility_heuristic, "SemanticUtilityFactory");
}
