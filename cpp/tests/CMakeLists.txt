set(CR_REACH_FLOW_TEST_SRC_FILES
        collision_checker/test_collision_checker_factory.cpp
        collision_checker/test_conversion.cpp

        driving_corridor/test_connected_component_extractor.cpp
        driving_corridor/test_driving_corridor_extractor.cpp
        driving_corridor/test_filtering_driving_corridor_extractor.cpp
        driving_corridor/cost_functions/test_lazy_lex_value.cpp
        driving_corridor/cost_functions/connected_component/test_area_cost.cpp
        driving_corridor/cost_functions/connected_component/test_lexicographic_cost.cpp
        driving_corridor/cost_functions/connected_component/test_neg_exp_sum_cost.cpp
        driving_corridor/cost_functions/connected_component/test_predictive_cost.cpp
        driving_corridor/cost_functions/connected_component/test_sum_cost.cpp
        driving_corridor/cost_functions/connected_component/test_time_step_cost.cpp
        driving_corridor/cost_functions/connected_component/test_trap_state_cost.cpp
        driving_corridor/cost_functions/connected_component/test_weighted_mean_cost.cpp
        driving_corridor/cost_functions/connected_component/test_weighted_sum_cost.cpp
        driving_corridor/cost_functions/reach_node/test_cached_cost.cpp
        driving_corridor/cost_functions/reach_node/test_mean_v_lon_cost.cpp

        executors/test_reachability_analysis.cpp
        executors/test_reach_executor.cpp
        executors/frontiers/test_accumulating_best_first_frontier.cpp
        executors/frontiers/test_breadth_first_frontier.cpp
        executors/frontiers/test_non_accumulating_best_first_frontier.cpp
        executors/frontiers/helper/test_accumulating_lazy_lex_value.cpp

        graphs/test_component_graph.cpp
        graphs/test_reach_graph.cpp
        graphs/test_timed_graph.cpp

        initializers/base_set/test_cartesian_uncertainty_initializer.cpp
        initializers/base_set/test_curvilinear_uncertainty_initializer.cpp

        layers/collision/test_collision_filter.cpp
        layers/meta/test_grouped.cpp
        layers/meta/test_sequential.cpp
        layers/meta/test_timed.cpp
        layers/propagation/test_point_mass_propagator.cpp
        layers/repartition/test_position_repartitioner.cpp
        layers/repartition/helper/test_segment_tree.cpp
        layers/repartition/helper/test_sweep_line.cpp
        layers/semantic/test_regionizer.cpp
        layers/semantic/test_semantic_splitter.cpp

        model_checking/predicates/predicate_test_setup.cpp
        model_checking/predicates/braking/test_keeps_safe_distance_prec_predicate.cpp
        model_checking/predicates/ego_independent/test_ego_independent_predicate.cpp
        model_checking/predicates/general/test_cut_in_predicate.cpp
        model_checking/predicates/intersection/test_causes_braking_intersection_predicate.cpp
        model_checking/predicates/position/test_behind_obstacle_predicate.cpp
        model_checking/predicates/position/test_in_front_of_obstacle_predicate.cpp
        model_checking/predicates/position/test_in_lanelet_predicate.cpp
        model_checking/predicates/position/test_in_same_lane_predicate.cpp
        model_checking/predicates/position/test_left_of_obstacle_predicate.cpp
        model_checking/predicates/position/test_on_lanelet_with_type_predicate.cpp
        model_checking/predicates/position/test_on_main_carriageway_left_lane_predicate.cpp
        model_checking/predicates/position/test_on_main_carriageway_right_lane_predicate.cpp
        model_checking/predicates/position/test_right_of_obstacle_predicate.cpp
        model_checking/predicates/position/test_ego_in_intersection_conflict_area_of_predicate.cpp
        model_checking/predicates/position/test_in_intersection_conflict_area_of_ego_predicate.cpp
        model_checking/predicates/priority/test_ego_has_priority_predicate.cpp
        model_checking/predicates/priority/test_ego_turning_direction_predicate.cpp
        model_checking/predicates/priority/test_turning_direction_predicate.cpp
        model_checking/predicates/velocity/test_drives_faster_predicate.cpp
        model_checking/predicates/velocity/test_slightly_higher_speed_predicate.cpp
        model_checking/predicates/velocity/test_reverses_predicate.cpp

        model_checking/test_spot_helper.cpp

        post_processors/test_center_to_rear_shifter.cpp
        post_processors/meta/test_sequential.cpp
        post_processors/pruning/test_dangling_node_pruner.cpp
        post_processors/pruning/test_goal_region_pruner.cpp
        post_processors/pruning/test_semantic_final_state_pruner.cpp

        sets/test_base_set.cpp
        sets/test_conversion.cpp
        sets/test_polygon.cpp
        sets/test_rectangle.cpp
        sets/test_rectangle_splitter.cpp
        sets/test_line.cpp
        sets/test_vertex.cpp

        utility_functions.cpp
)

add_executable(cr_reach_flow_test
        ${CR_REACH_FLOW_TEST_SRC_FILES}
        all_tests.cpp
)

target_include_directories(cr_reach_flow_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(cr_reach_flow_test PRIVATE
        cr_reach_flow
        GTest::gtest
        GTest::gmock
        spdlog::spdlog
)

target_compile_definitions(cr_reach_flow_test PRIVATE CR_REACH_FLOW_UNIT_TESTING)

target_precompile_headers(cr_reach_flow_test PRIVATE
        <gtest/gtest.h>
)

include(GoogleTest)
# queries the compiled executable for tests, this requires the executable to be runnable. if you are
# cross compiling, make sure to properly set CMAKE_CROSSCOMPILING_EMULATOR.
gtest_discover_tests(
        cr_reach_flow_test
        # TEST_PREFIX "./"
        # increase the discovery timeout for `cr_reach_flow_test --gtest_list_tests`
        DISCOVERY_TIMEOUT 60
        WORKING_DIRECTORY ${PROJECT_BINARY_DIR}
        XML_OUTPUT_DIR ${PROJECT_BINARY_DIR}/test-reports
)
