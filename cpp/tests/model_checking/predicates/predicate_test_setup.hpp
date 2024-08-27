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

    std::shared_ptr<World> world_two;
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs_two;

    TestEnvironments();

    static Environment setup_env_one();
    static Environment setup_env_two();
};
