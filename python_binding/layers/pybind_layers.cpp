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

#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_set.h>
#include <nanobind/stl/vector.h>

#include <utility>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::layers;

using reach_flow::nodes::DynamicReachNode;

void export_layers(nb::module_ &module) {
    auto layers = module.def_submodule("layers", "Computation layers for reachability analysis.");

    nb::class_<Layer<DynamicReachNode>>(layers, "Layer")
        .def("process", &Layer<DynamicReachNode>::process, "time_step"_a, "node"_a, "initialize"_a = false)
        .def("process_all", &Layer<DynamicReachNode>::process_all, "time_step"_a, "nodes"_a, "initialize"_a = false);

    export_collision(layers);
    export_meta_layers(layers);
    export_propagation(layers);
    export_repartition(layers);
    export_semantic(layers);
}

void export_collision(nb::module_ &module) {
    const auto m_collision = module.def_submodule("collision", "Collision detection layers.");

    nb::class_<reach_flow::layers::collision::CollisionFilter<DynamicReachNode>, Layer<DynamicReachNode>>(
        m_collision, "CollisionFilter")
        .def(nb::init<::collision::CollisionCheckerPtr, double, int>(), "collision_checker"_a,
             "terminal_radius"_a = reach_flow::layers::collision::CollisionFilterBase::default_terminal_radius,
             "num_threads"_a = reach_flow::layers::collision::CollisionFilterBase::default_num_threads);
}

void export_meta_layers(nb::module_ &module) {
    const auto meta = module.def_submodule("meta", "Meta layers that combine other layers.");

    nb::class_<meta::Grouped<DynamicReachNode, DynamicReachNode::automaton_annotation>, Layer<DynamicReachNode>>(
        meta, "GroupedByAutomatonStates")
        .def(nb::init<std::shared_ptr<Layer<DynamicReachNode>>>(), "inner_layer"_a);

    nb::class_<meta::Sequential<DynamicReachNode>, Layer<DynamicReachNode>>(meta, "Sequential")
        .def(nb::init<std::vector<std::shared_ptr<Layer<DynamicReachNode>>>>(), "layers"_a);

    nb::class_<meta::Timed<DynamicReachNode>, Layer<DynamicReachNode>>(meta, "Timed")
        .def(nb::init<std::shared_ptr<Layer<DynamicReachNode>>>(), "inner_layer"_a)
        .def_prop_ro("execution_time_us", &meta::Timed<DynamicReachNode>::get_execution_time_us)
        .def_prop_ro("execution_time_s", &meta::Timed<DynamicReachNode>::get_execution_time_s)
        .def("reset_execution_time", &meta::Timed<DynamicReachNode>::reset_execution_time);
}

void export_propagation(nb::module_ &module) {
    auto propagation = module.def_submodule("propagation", "Propagation layers to progress time.");

    nb::class_<propagation::PointMassParameters>(propagation, "PointMassParameters")
        .def(nb::init<>())
        .def_rw("a_lon_min", &propagation::PointMassParameters::a_lon_min)
        .def_rw("a_lon_max", &propagation::PointMassParameters::a_lon_max)
        .def_rw("a_lat_min", &propagation::PointMassParameters::a_lat_min)
        .def_rw("a_lat_max", &propagation::PointMassParameters::a_lat_max)
        .def_rw("v_lon_min", &propagation::PointMassParameters::v_lon_min)
        .def_rw("v_lon_max", &propagation::PointMassParameters::v_lon_max)
        .def_rw("v_lat_min", &propagation::PointMassParameters::v_lat_min)
        .def_rw("v_lat_max", &propagation::PointMassParameters::v_lat_max);

    nb::class_<propagation::PointMassPropagator<DynamicReachNode>, Layer<DynamicReachNode>>(propagation,
                                                                                            "PointMassPropagator")
        .def(nb::init<double, const propagation::PointMassParameters &>(), "dt"_a, "params"_a);
}

void export_repartition(nb::module_ &module) {
    const auto repartition = module.def_submodule("repartition", "Repartitioning layers to merge nodes.");

    nb::class_<repartition::PositionRepartitioner<DynamicReachNode>, Layer<DynamicReachNode>>(repartition,
                                                                                              "PositionRepartitioner")
        .def(nb::init<double, int>(), "grid_size"_a = repartition::PositionRepartitionerBase::default_grid_size,
             "num_threads"_a = repartition::PositionRepartitionerBase::default_num_threads);
}

void export_semantic(nb::module_ &module) {
    const auto semantic = module.def_submodule("semantic", "Semantic layers to consider traffic rules.");

    nb::class_<semantic::splitters::SemanticSplitterParameters>(semantic, "SemanticSplitterParameters")
        .def(nb::init<>())
        .def_rw("minimum_region_area", &semantic::splitters::SemanticSplitterParameters::minimum_region_area)
        .def_rw("lanelet_inflation_radius", &semantic::splitters::SemanticSplitterParameters::lanelet_inflation_radius)
        .def_rw("predicate_config", &semantic::splitters::SemanticSplitterParameters::predicate_config)
        .def_rw("route_lanelet_ids", &semantic::splitters::SemanticSplitterParameters::route_lanelet_ids);

    nb::class_<semantic::SemanticSplitter<DynamicReachNode>, Layer<DynamicReachNode>>(semantic, "SemanticSplitter")
        .def(
            "__init__",
            [](semantic::SemanticSplitter<DynamicReachNode> *self,
               const std::shared_ptr<reach_flow::model_checking::FiniteAutomaton> &automaton,
               const std::string &scenario_path, double dt,
               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs,
               const semantic::splitters::SemanticSplitterParameters &params) {
                auto world = pybind_helper::open_world(scenario_path, dt);
                new (self) semantic::SemanticSplitter<DynamicReachNode>{automaton, std::move(world), ego_ccs, params};
            },
            "automaton"_a, "scenario_path"_a, "dt"_a, "ego_ccs"_a, "params"_a)
        .def_prop_ro("lanelet_regions", &semantic::SemanticSplitter<DynamicReachNode>::get_lanelet_regions);
}
