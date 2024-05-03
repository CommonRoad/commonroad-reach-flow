#include "cr_reach_flow/hello.hpp"

// Drivability checker
#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

// Environment model
#include <commonroad_cpp/roadNetwork/road_network.h>
#include <commonroad_cpp/world.h>

// Spot
#include <spot/tl/formula.hh>
#include <spot/tl/parse.hh>

std::string reach_flow::hello() {
    spot::formula phi = spot::parse_formula("G a -> X (b | c)");
    collision::CollisionChecker checker{};
    geometry::CurvilinearCoordinateSystem ccs{{{0, 0}, {1, 1}, {2, 2}}};
    auto roadNetwork = std::make_shared<RoadNetwork>(std::vector<std::shared_ptr<Lanelet>>{});
    World world{"TestWorld", 0, roadNetwork, {}, {}, 0.1};
    return "Hello, CommonRoad (from C++)!";
}
