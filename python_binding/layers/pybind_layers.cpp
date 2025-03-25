#include "pybind_layers.hpp"

#include "../helper/world.hpp"

#include "cr_reach_flow/layers/collision/collision_filter.hpp"
#include "cr_reach_flow/layers/meta/grouped.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/meta/timed.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/layers/repartition/position_repartitioner.hpp"
#include "cr_reach_flow/layers/semantic/semantic_splitter.hpp"
#include "cr_reach_flow/nodes/dynamic_reach_node.hpp"

#include <pybind11/stl.h>

#include <utility>

using namespace reach_flow::layers;

using reach_flow::nodes::DynamicReachNode;

void export_layers(py::module &module) {
    auto layers = module.def_submodule("layers", "Computation layers for reachability analysis.");

    py::class_<Layer<DynamicReachNode>, std::shared_ptr<Layer<DynamicReachNode>>>(layers, "Layer")
        .def("process", &Layer<DynamicReachNode>::process, py::arg("time_step"), py::arg("node"),
             py::arg("initialize") = false)
        .def("process_all", &Layer<DynamicReachNode>::process_all, py::arg("time_step"), py::arg("nodes"),
             py::arg("initialize") = false);

    export_collision(layers);
    export_meta_layers(layers);
    export_propagation(layers);
    export_repartition(layers);
    export_semantic(layers);
}

void export_collision(py::module &module) {
    const auto collision = module.def_submodule("collision", "Collision detection layers.");

    py::class_<reach_flow::layers::collision::CollisionFilter<DynamicReachNode>,
               std::shared_ptr<reach_flow::layers::collision::CollisionFilter<DynamicReachNode>>,
               Layer<DynamicReachNode>>(collision, "CollisionFilter")
        .def(py::init<::collision::CollisionCheckerPtr, double, int, double>(), py::arg("collision_checker"),
             py::arg("terminal_radius") = reach_flow::layers::collision::CollisionFilterBase::default_terminal_radius,
             py::arg("num_threads") = reach_flow::layers::collision::CollisionFilterBase::default_num_threads,
             py::arg("stop_omp_task_threshold_factor") =
                 reach_flow::layers::collision::CollisionFilterBase::default_stop_omp_task_threshold_factor);
}

void export_meta_layers(py::module &module) {
    const auto meta = module.def_submodule("meta", "Meta layers that combine other layers.");

    py::class_<meta::Grouped<DynamicReachNode, DynamicReachNode::automaton_annotation>,
               std::shared_ptr<meta::Grouped<DynamicReachNode, DynamicReachNode::automaton_annotation>>,
               Layer<DynamicReachNode>>(meta, "GroupedByAutomatonStates")
        .def(py::init<std::shared_ptr<Layer<DynamicReachNode>>>(), py::arg("inner_layer"));

    py::class_<meta::Sequential<DynamicReachNode>, std::shared_ptr<meta::Sequential<DynamicReachNode>>,
               Layer<DynamicReachNode>>(meta, "Sequential")
        .def(py::init<std::vector<std::shared_ptr<Layer<DynamicReachNode>>>>(), py::arg("layers"));

    py::class_<meta::Timed<DynamicReachNode>, std::shared_ptr<meta::Timed<DynamicReachNode>>, Layer<DynamicReachNode>>(
        meta, "Timed")
        .def(py::init<std::shared_ptr<Layer<DynamicReachNode>>>(), py::arg("inner_layer"))
        .def_property_readonly("execution_time_us", &meta::Timed<DynamicReachNode>::get_execution_time_us)
        .def_property_readonly("execution_time_s", &meta::Timed<DynamicReachNode>::get_execution_time_s)
        .def("reset_execution_time", &meta::Timed<DynamicReachNode>::reset_execution_time);
}

void export_propagation(py::module &module) {
    auto propagation = module.def_submodule("propagation", "Propagation layers to progress time.");

    py::class_<propagation::PointMassParameters>(propagation, "PointMassParameters")
        .def(py::init<>())
        .def_readwrite("a_lon_min", &propagation::PointMassParameters::a_lon_min)
        .def_readwrite("a_lon_max", &propagation::PointMassParameters::a_lon_max)
        .def_readwrite("a_lat_min", &propagation::PointMassParameters::a_lat_min)
        .def_readwrite("a_lat_max", &propagation::PointMassParameters::a_lat_max)
        .def_readwrite("v_lon_min", &propagation::PointMassParameters::v_lon_min)
        .def_readwrite("v_lon_max", &propagation::PointMassParameters::v_lon_max)
        .def_readwrite("v_lat_min", &propagation::PointMassParameters::v_lat_min)
        .def_readwrite("v_lat_max", &propagation::PointMassParameters::v_lat_max);

    py::class_<propagation::PointMassPropagator<DynamicReachNode>,
               std::shared_ptr<propagation::PointMassPropagator<DynamicReachNode>>, Layer<DynamicReachNode>>(
        propagation, "PointMassPropagator")
        .def(py::init<double, const propagation::PointMassParameters &>(), py::arg("dt"), py::arg("params"));
}

void export_repartition(py::module &module) {
    const auto repartition = module.def_submodule("repartition", "Repartitioning layers to merge nodes.");

    py::class_<repartition::PositionRepartitioner<DynamicReachNode>,
               std::shared_ptr<repartition::PositionRepartitioner<DynamicReachNode>>, Layer<DynamicReachNode>>(
        repartition, "PositionRepartitioner")
        .def(py::init<double, int>(), py::arg("grid_size") = repartition::PositionRepartitionerBase::default_grid_size,
             py::arg("num_threads") = repartition::PositionRepartitionerBase::default_num_threads);
}

void export_semantic(py::module &module) {
    const auto semantic = module.def_submodule("semantic", "Semantic layers to consider traffic rules.");

    py::class_<semantic::splitters::SemanticSplitterParameters>(semantic, "SemanticSplitterParameters")
        .def(py::init<>())
        .def_readwrite("minimum_region_area", &semantic::splitters::SemanticSplitterParameters::minimum_region_area)
        .def_readwrite("lanelet_inflation_radius",
                       &semantic::splitters::SemanticSplitterParameters::lanelet_inflation_radius)
        .def_readwrite("predicate_config", &semantic::splitters::SemanticSplitterParameters::predicate_config)
        .def_readwrite("route_lanelet_ids", &semantic::splitters::SemanticSplitterParameters::route_lanelet_ids);

    py::class_<semantic::SemanticSplitter<DynamicReachNode>,
               std::shared_ptr<semantic::SemanticSplitter<DynamicReachNode>>, Layer<DynamicReachNode>>(
        semantic, "SemanticSplitter")
        .def(py::init([](const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
                         const std::string &scenario_path, double dt,
                         const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
                         const semantic::splitters::SemanticSplitterParameters &params) {
                 auto world = pybind_helper::open_world(scenario_path, dt);
                 return semantic::SemanticSplitter<DynamicReachNode>{automaton, std::move(world), ego_ccs, params};
             }),
             py::arg("automaton"), py::arg("scenario_path"), py::arg("dt"), py::arg("ego_ccs"), py::arg("params"))
        .def_property_readonly("lanelet_regions", &semantic::SemanticSplitter<DynamicReachNode>::get_lanelet_regions);
}
