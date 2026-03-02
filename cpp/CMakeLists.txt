set(CR_REACH_FLOW_SRC_FILES
        src/collision_checker/collision_checker_factory.cpp
        src/collision_checker/conversion.cpp

        src/driving_corridor/cost_functions/connected_component/area_cost.cpp
        src/driving_corridor/cost_functions/reach_node/mean_v_lon_cost.cpp

        src/initializers/base_set/cartesian_uncertainty_initializer.cpp
        src/initializers/base_set/curvilinear_uncertainty_initializer.cpp
        src/initializers/base_set/uncertainty_initializer.cpp

        src/layers/collision/collision_filter.cpp
        src/layers/propagation/point_mass_propagator.cpp
        src/layers/repartition/position_repartitioner.cpp
        src/layers/repartition/helper/segment_tree.cpp
        src/layers/repartition/helper/sweep_line.cpp
        src/layers/semantic/regions/region.cpp
        src/layers/semantic/regions/regionizer.cpp
        src/layers/semantic/semantic_splitter.cpp
        src/layers/semantic/splitters/minterm_base_set_splitter.cpp

        src/model_checking/finite_automaton.cpp
        src/model_checking/spot_helper.cpp
        src/model_checking/intersection_lanelet.cpp

        src/nodes/collision_reach_node.cpp
        src/nodes/semantic_reach_node.cpp
        src/nodes/dynamic_reach_node.cpp

        src/sets/base_set.cpp
        src/sets/polygon.cpp
        src/sets/rectangle.cpp
        src/sets/rectangle_splitter.cpp
        src/sets/vertex.cpp
        src/sets/line.cpp
        src/sets/conversion.cpp

        src/suites/reach_suite_factory.cpp
)

set(CR_REACH_FLOW_HDR_FILES
        include/cr_reach_flow/collision_checker/collision_checker_factory.hpp
        include/cr_reach_flow/collision_checker/conversion.hpp

        include/cr_reach_flow/driving_corridor/connected_component_extractor.hpp
        include/cr_reach_flow/driving_corridor/driving_corridor.hpp
        include/cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp
        include/cr_reach_flow/driving_corridor/filtering_driving_corridor_extractor.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/cost_factory.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/area_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/lexicographic_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/time_step_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/neg_exp_sum_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/predictive_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/sum_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/trap_state_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_mean_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/connected_component/weighted_sum_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/reach_node/cached_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/reach_node/mean_v_lon_cost.hpp
        include/cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp

        include/cr_reach_flow/executors/reachability_analysis.hpp
        include/cr_reach_flow/executors/reach_executor.hpp
        include/cr_reach_flow/executors/reach_node_tracker.hpp
        include/cr_reach_flow/executors/frontiers/accumulating_best_first_frontier.hpp
        include/cr_reach_flow/executors/frontiers/best_first_frontier.hpp
        include/cr_reach_flow/executors/frontiers/breadth_first_frontier.hpp
        include/cr_reach_flow/executors/frontiers/frontier.hpp
        include/cr_reach_flow/executors/frontiers/frontier_factory.hpp
        include/cr_reach_flow/executors/frontiers/non_accumulating_best_first_frontier.hpp
        include/cr_reach_flow/executors/frontiers/helper/accumulating_lazy_lex_value.hpp

        include/cr_reach_flow/graphs/component_graph.hpp
        include/cr_reach_flow/graphs/reach_graph.hpp
        include/cr_reach_flow/graphs/timed_graph.hpp

        include/cr_reach_flow/initializers/node_initializer.hpp
        include/cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp
        include/cr_reach_flow/initializers/base_set/curvilinear_uncertainty_initializer.hpp
        include/cr_reach_flow/initializers/base_set/uncertainty_initializer.hpp

        include/cr_reach_flow/layers/layer.hpp
        include/cr_reach_flow/layers/collision/collision_filter.hpp
        include/cr_reach_flow/layers/meta/grouped.hpp
        include/cr_reach_flow/layers/meta/sequential.hpp
        include/cr_reach_flow/layers/meta/timed.hpp
        include/cr_reach_flow/layers/propagation/point_mass_propagator.hpp
        include/cr_reach_flow/layers/repartition/position_repartitioner.hpp
        include/cr_reach_flow/layers/repartition/helper/segment_tree.hpp
        include/cr_reach_flow/layers/repartition/helper/sweep_line.hpp
        include/cr_reach_flow/layers/semantic/regions/region.hpp
        include/cr_reach_flow/layers/semantic/regions/regionizer.hpp
        include/cr_reach_flow/layers/semantic/semantic_splitter.hpp
        include/cr_reach_flow/layers/semantic/splitters/minterm_base_set_splitter.hpp
        include/cr_reach_flow/layers/semantic/splitters/semantic_splitter_parameters.hpp

        include/cr_reach_flow/model_checking/finite_automaton.hpp
        include/cr_reach_flow/model_checking/minterm.hpp
        include/cr_reach_flow/model_checking/spot_helper.hpp
        include/cr_reach_flow/model_checking/intersection_lanelet.hpp

        include/cr_reach_flow/nodes/collision_reach_node.hpp
        include/cr_reach_flow/nodes/semantic_reach_node.hpp
        include/cr_reach_flow/nodes/dynamic_reach_node.hpp
        include/cr_reach_flow/nodes/concepts/annotated.hpp
        include/cr_reach_flow/nodes/concepts/base_set_initializable.hpp
        include/cr_reach_flow/nodes/concepts/base_set_represented.hpp
        include/cr_reach_flow/nodes/concepts/collision_checkable.hpp
        include/cr_reach_flow/nodes/concepts/has_driving_corridor_group.hpp
        include/cr_reach_flow/nodes/concepts/propagatable.hpp
        include/cr_reach_flow/nodes/concepts/repartitionable.hpp
        include/cr_reach_flow/nodes/concepts/semantic_splittable.hpp
        include/cr_reach_flow/nodes/concepts/tracks_parents.hpp

        include/cr_reach_flow/post_processors/center_to_rear_shifter.hpp
        include/cr_reach_flow/post_processors/post_processor.hpp
        include/cr_reach_flow/post_processors/meta/sequential.hpp
        include/cr_reach_flow/post_processors/pruning/dangling_node_pruner.hpp
        include/cr_reach_flow/post_processors/pruning/goal_region_pruner.hpp
        include/cr_reach_flow/post_processors/pruning/semantic_final_state_pruner.hpp

        include/cr_reach_flow/sets/base_set.hpp
        include/cr_reach_flow/sets/polygon.hpp
        include/cr_reach_flow/sets/rectangle.hpp
        include/cr_reach_flow/sets/rectangle_splitter.hpp
        include/cr_reach_flow/sets/vertex.hpp
        include/cr_reach_flow/sets/line.hpp
        include/cr_reach_flow/sets/conversion.hpp

        include/cr_reach_flow/suites/reach_suite.hpp
        include/cr_reach_flow/suites/reach_suite_factory.hpp
)

set(CR_REACH_FLOW_PREDICATES_SRC_FILES
        src/model_checking/predicates/predicate.cpp
        src/model_checking/predicates/predicate_factory.cpp
        src/model_checking/predicates/region_dependent_predicate.cpp
        src/model_checking/predicates/region_independent_predicate.cpp

        src/model_checking/predicates/braking/keeps_safe_distance_prec_predicate.cpp

        src/model_checking/predicates/ego_independent/ego_independent_predicate.cpp

        src/model_checking/predicates/general/cut_in_predicate.cpp

        src/model_checking/predicates/position/behind_obstacle_predicate.cpp
        src/model_checking/predicates/position/in_front_of_obstacle_predicate.cpp
        src/model_checking/predicates/position/ego_in_intersection_conflict_area_of_predicate.cpp
        src/model_checking/predicates/position/in_intersection_conflict_area_of_ego_predicate.cpp
        src/model_checking/predicates/position/in_lanelet_predicate.cpp
        src/model_checking/predicates/position/in_same_lane_predicate.cpp
        src/model_checking/predicates/position/left_of_obstacle_predicate.cpp
        src/model_checking/predicates/position/on_lanelet_with_type_predicate.cpp
        src/model_checking/predicates/position/on_main_carriageway_left_lane_predicate.cpp
        src/model_checking/predicates/position/on_main_carriageway_right_lane_predicate.cpp
        src/model_checking/predicates/position/right_of_obstacle_predicate.cpp

        src/model_checking/predicates/priority/ego_has_priority_predicate.cpp
        src/model_checking/predicates/priority/ego_turning_direction_predicate.cpp
        src/model_checking/predicates/priority/turning_direction_predicate.cpp

        src/model_checking/predicates/velocity/drives_faster_predicate.cpp
        src/model_checking/predicates/velocity/slightly_higher_speed_predicate.cpp
        src/model_checking/predicates/velocity/reverses_predicate.cpp

        src/model_checking/predicates/intersection/causes_braking_intersection_predicate.cpp
)

set(CR_REACH_FLOW_PREDICATES_HDR_FILES
        include/cr_reach_flow/model_checking/predicates/predicate.hpp
        include/cr_reach_flow/model_checking/predicates/predicate_config.hpp
        include/cr_reach_flow/model_checking/predicates/predicate_factory.hpp
        include/cr_reach_flow/model_checking/predicates/region_dependent_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/region_independent_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/braking/keeps_safe_distance_prec_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/ego_independent/ego_independent_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/general/cut_in_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/position/behind_obstacle_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/in_front_of_obstacle_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/ego_in_intersection_conflict_area_of_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/in_intersection_conflict_area_of_ego_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/in_lanelet_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/in_same_lane_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/left_of_obstacle_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/on_lanelet_with_type_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/on_main_carriageway_left_lane_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/on_main_carriageway_right_lane_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/position/right_of_obstacle_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/priority/ego_has_priority_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/priority/ego_turning_direction_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/priority/turning_direction_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/velocity/drives_faster_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/velocity/slightly_higher_speed_predicate.hpp
        include/cr_reach_flow/model_checking/predicates/velocity/reverses_predicate.hpp

        include/cr_reach_flow/model_checking/predicates/intersection/causes_braking_intersection_predicate.hpp
)

add_library(cr_reach_flow ${CR_REACH_FLOW_SRC_FILES} ${CR_REACH_FLOW_PREDICATES_SRC_FILES})

target_sources(cr_reach_flow PRIVATE ${CR_REACH_FLOW_HDR_FILES} ${CR_REACH_FLOW_PREDICATES_HDR_FILES})

if (CMAKE_VERSION VERSION_GREATER_EQUAL 3.23.0)
    target_sources(
            cr_reach_flow
            INTERFACE
            FILE_SET cr_reach_flow_headers
            TYPE HEADERS
            BASE_DIRS include
            FILES ${CR_REACH_FLOW_HDR_FILES}
    )
endif ()

# select C++ standard for this target and all dependent targets
target_compile_features(cr_reach_flow PUBLIC cxx_std_20)

# build position independent code so that we can link this in the Python bindings (builds shared lib)
set_property(TARGET cr_reach_flow PROPERTY POSITION_INDEPENDENT_CODE ON)


target_include_directories(cr_reach_flow
        PUBLIC
        $<INSTALL_INTERFACE:include>
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/cpp/include>
)

target_link_libraries(cr_reach_flow
        PRIVATE
        spdlog::spdlog
        OpenMP::OpenMP_CXX
)

target_link_libraries(cr_reach_flow
        PUBLIC
        Eigen3::Eigen
        Boost::headers
        Boost::geometry
        Boost::graph
        Spot::Spot
        CommonRoadDC::crcc
        CommonRoadCLCS::crccosy
        EnvironmentModel::env_model
)

add_library(CommonRoadReachFlow::cr_reach_flow ALIAS cr_reach_flow)

if (${PROJECT_NAME}_IS_TOP_LEVEL)
    foreach (target IN ITEMS cr_reach_flow)
        # this adds many warnings to the build. They usually help to find some bugs
        # TODO: Check whether each warning flag is actually supported by the compiler before adding it
        if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
            target_compile_options(${target} PRIVATE -Wall -Wextra -Wconversion
                    -pedantic -Wfatal-errors -Wno-unused-parameter)
        endif ()
        if (CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
            target_compile_options(${target} PRIVATE /W3)
        endif ()
    endforeach ()
endif ()
