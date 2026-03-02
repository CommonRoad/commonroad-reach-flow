#pragma once

#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

struct TestEnvironments {
    using Environment = std::pair<std::shared_ptr<World>, std::shared_ptr<geometry::CurvilinearCoordinateSystem>>;

    static constexpr size_t time_step = 0;

    static constexpr size_t id_obstacle_one = 100;
    static constexpr size_t id_lanelet_one = 42;

    std::shared_ptr<World> world_one;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_one;

    static constexpr size_t two_id_lb = 1;
    static constexpr size_t two_id_lt = 2;
    static constexpr size_t two_id_rb = 3;
    static constexpr size_t two_id_rt = 4;
    static constexpr size_t two_id_obstacle = 100;

    std::shared_ptr<World> world_two;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_two;

    static constexpr size_t cut_in_id_l = 1;
    static constexpr size_t cut_in_id_r = 2;
    static constexpr size_t cut_in_id_obs_cutting = 100;
    static constexpr size_t cut_in_id_obs_not_cutting = 101;

    std::shared_ptr<World> world_cut_in;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_cut_in;

    static constexpr size_t intersection_conflict_area_id_ego_lane = 1;
    static constexpr size_t intersection_conflict_area_id_obs_lane = 2;
    static constexpr size_t intersection_conflict_area_id_obstacle = 100;
    static constexpr size_t intersection_conflict_area_id_obstacle_intersecting = 101;
    static constexpr size_t causes_braking_intersection_id_obstacle = 200;

    std::shared_ptr<World> world_intersection_conflict_area;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_intersection_conflict_area;

    static constexpr size_t scenario_yield_id_obstacle_38 = 38;

    std::shared_ptr<World> world_scenario_yield;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_scenario_yield;

    static constexpr size_t causes_braking_intersection_2parts_id_ego_lane = 3;
    static constexpr size_t causes_braking_intersection_2parts_id_obs_lane = 4;
    static constexpr size_t causes_braking_intersection_3parts_id_ego_lane = 5;
    static constexpr size_t causes_braking_intersection_3parts_id_obs_lane = 6;
    static constexpr size_t causes_braking_intersection_simple_id_ego_lane = 7;
    static constexpr size_t causes_braking_intersection_simple_id_obs_lane = 8;
    std::shared_ptr<World> world_causes_braking_intersection_2parts;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_causes_braking_intersection_2parts;
    std::shared_ptr<World> world_causes_braking_intersection_3parts;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_causes_braking_intersection_3parts;
    std::shared_ptr<World> world_causes_braking_intersection_simple;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_causes_braking_intersection_simple;
    TestEnvironments();

    static Environment setup_env_one();
    static Environment setup_env_two();
    static Environment setup_env_cut_in();
    static Environment setup_env_intersection_conflict_area();
    static Environment setup_env_from_scenario_yield();
    static Environment setup_env_causes_braking_intersection_2parts();
    static Environment setup_env_causes_braking_intersection_3parts();
    static Environment setup_env_causes_braking_intersection_simple();
};
