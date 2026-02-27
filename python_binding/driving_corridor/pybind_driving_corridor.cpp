#include "pybind_driving_corridor.hpp"

#include "../helper/py_connected_component_cost.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/cost_factory.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/driving_corridor/filtering_driving_corridor_extractor.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::driving_corridor;

using reach_flow::graphs::ReachGraph;
using reach_flow::nodes::CollisionReachNode;
using reach_flow::nodes::DynamicReachNode;
using reach_flow::nodes::SemanticReachNode;

template <typename T> void export_driving_corridor(nb::module_ &module, const char *name) {
    nb::class_<DrivingCorridor<T>>(module, name)
        .def(nb::init<ReachGraph<T>>(), "reach_graph"_a)
        .def_prop_ro("reach_graph", &DrivingCorridor<T>::get_reach_graph)
        .def("get_nodes_at_step", &DrivingCorridor<T>::get_nodes_at_step, "time_step"_a);
}

template <typename D, typename T> void export_driving_corridor_extractor(nb::module_ &module, const char *name) {
    nb::class_<D>(module, name)
        .def(nb::init<std::optional<
                 std::shared_ptr<cost_functions::connected_component::ConnectedComponentCost<T, double>>>>(),
             "cost_functions"_a = nb::none())
        .def("extract", &D::extract, "component_graph"_a, "max_corridors"_a = std::numeric_limits<int>::max())
        .def("extract_with_costs", &D::extract_with_costs, "component_graph"_a,
             "max_corridors"_a = std::numeric_limits<int>::max());
}

template <typename T> void export_regular_driving_corridor_extractor(nb::module_ &module, const char *name) {
    export_driving_corridor_extractor<DrivingCorridorExtractor<T>, T>(module, name);
}

template <typename T> void export_filtering_driving_corridor_extractor(nb::module_ &module, const char *name) {
    export_driving_corridor_extractor<FilteringDrivingCorridorExtractor<T>, T>(module, name);
}

void export_driving_corridor(nb::module_ &module) {
    auto driving_corridor =
        module.def_submodule("driving_corridor", "Classes related to driving corridors and their extraction.");

    export_cost_functions(driving_corridor);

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

template <typename T> void export_reach_node_cost(nb::module_ &module, const char *name) {
    nb::class_<cost_functions::reach_node::ReachNodeCost<T>>(module, name)
        .def("compute_cost", &cost_functions::reach_node::ReachNodeCost<T>::compute_cost, "reach_node"_a,
             "time_step"_a);
}

template <typename T, std::totally_ordered U>
void export_connected_component_cost(py::module &module, const char *name) {
    py::class_<cost_functions::connected_component::ConnectedComponentCost<T, U>,
               std::shared_ptr<cost_functions::connected_component::ConnectedComponentCost<T, U>>,
               PyConnectedComponentCost<T, U>>(module, name)
        .def(py::init<>())
        .def("compute_cost", &cost_functions::connected_component::ConnectedComponentCost<T, U>::compute_cost,
             "conn_comp"_a, "time_step"_a);
}

template <typename T> void export_cost_factory(nb::module_ &module, const char *name) {
    nb::class_<cost_functions::CostFactory<T>>(module, name)
        .def_static("make_mean_v_lon_cost", &cost_functions::CostFactory<T>::make_mean_v_lon_cost)
        .def_static("make_cached_cost", &cost_functions::CostFactory<T>::make_cached_cost, "inner"_a)
        .def_static("make_sum_cost", &cost_functions::CostFactory<T>::make_sum_cost, "reach_node_cost"_a)
        .def_static("make_neg_exp_sum_cost", &cost_functions::CostFactory<T>::make_neg_exp_sum_cost,
                    "reach_node_cost"_a, "weight"_a = 1.0)
        .def_static("make_weighted_mean_cost", &cost_functions::CostFactory<T>::make_weighted_mean_cost,
                    "reach_node_cost"_a)
        .def_static("make_area_cost", &cost_functions::CostFactory<T>::make_area_cost, "weight"_a = 1.0,
                    "overlap_free"_a = false)
        .def_static("make_predictive_cost", &cost_functions::CostFactory<T>::make_predictive_cost, "inner"_a,
                    "component_graph_prev_cycle"_a, "time_step_offset"_a = 1,
                    "cost_clamp"_a = cost_functions::connected_component::PredictiveCost<T>::DEFAULT_CLAMP,
                    "minimal_intersection_area"_a =
                        cost_functions::connected_component::PredictiveCost<T>::DEFAULT_AREA)
        .def_static("make_weighted_sum_cost", &cost_functions::CostFactory<T>::make_weighted_sum_cost,
                    "weighted_cost_functions"_a);
}

void export_cost_functions(nb::module_ &module) {
    auto cost_functions = module.def_submodule("cost_functions", "cost functions for driving corridors.");

    export_reach_node_cost<CollisionReachNode>(cost_functions, "CollisionReachNodeCost");
    export_reach_node_cost<DynamicReachNode>(cost_functions, "DynamicReachNodeCost");
    export_reach_node_cost<SemanticReachNode>(cost_functions, "SemanticReachNodeCost");

    export_connected_component_cost<CollisionReachNode, double>(cost_functions, "CollisionDrivabilityCost");
    export_connected_component_cost<DynamicReachNode, double>(cost_functions, "DynamicDrivabilityCost");
    export_connected_component_cost<SemanticReachNode, double>(cost_functions, "SemanticDrivabilityCost");

    export_cost_factory<CollisionReachNode>(cost_functions, "CollisionCostFactory");
    export_cost_factory<DynamicReachNode>(cost_functions, "DynamicCostFactory");
    export_cost_factory<SemanticReachNode>(cost_functions, "SemanticCostFactory");
}
