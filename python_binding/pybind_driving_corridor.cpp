#include "pybind_reach_graph.hpp"

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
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

template <typename T> void export_driving_corridor_extractor(py::module &module, const char *name) {
    py::class_<DrivingCorridorExtractor<T>, std::shared_ptr<DrivingCorridorExtractor<T>>>(module, name)
        .def(py::init<>())
        .def(
            "extract",
            [](const DrivingCorridorExtractor<T> &self, const ReachGraph<T> &reach_graph,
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
        .def("extract_lateral", &DrivingCorridorExtractor<T>::extract_lateral, py::arg("driving_corridor"),
             py::arg("lon_trajectory"), py::arg("max_corridors") = std::numeric_limits<int>::max());
}

void export_driving_corridor(py::module &module) {
    auto driving_corridor =
        module.def_submodule("driving_corridor", "Classes related to driving corridors and their extraction.");

    export_driving_corridor<CollisionReachNode>(driving_corridor, "CollisionDrivingCorridor");
    export_driving_corridor<DynamicReachNode>(driving_corridor, "DynamicDrivingCorridor");
    export_driving_corridor<SemanticReachNode>(driving_corridor, "SemanticDrivingCorridor");

    export_driving_corridor_extractor<CollisionReachNode>(driving_corridor, "CollisionDrivingCorridorExtractor");
    export_driving_corridor_extractor<DynamicReachNode>(driving_corridor, "DynamicDrivingCorridorExtractor");
    export_driving_corridor_extractor<SemanticReachNode>(driving_corridor, "SemanticDrivingCorridorExtractor");
}
