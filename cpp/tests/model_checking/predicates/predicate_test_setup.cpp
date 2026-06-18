#include "predicate_test_setup.hpp"

#include "commonroad_cpp/interfaces/commonroad/input_utils.h"
#include "commonroad_cpp/obstacle/obstacle.h"
#include "commonroad_cpp/roadNetwork/lanelet/lanelet.h"
#include "commonroad_cpp/roadNetwork/road_network.h"

#include "utility_functions.hpp"

#include <commonroad_cpp/geometry/rectangle.h>
#include <numbers>

TestEnvironments::TestEnvironments() {
    auto [world1, ccs1] = setup_env_one();
    world_one = std::move(world1);
    ccs_one = std::move(ccs1);
    auto [world2, ccs2] = setup_env_two();
    world_two = std::move(world2);
    ccs_two = std::move(ccs2);
    auto [world3, ccs3] = setup_env_cut_in();
    world_cut_in = std::move(world3);
    ccs_cut_in = std::move(ccs3);
    auto [world4, ccs4] = setup_env_intersection_conflict_area();
    world_intersection_conflict_area = std::move(world4);
    ccs_intersection_conflict_area = std::move(ccs4);
    auto [world5, ccs5] = setup_env_from_scenario_yield();
    world_scenario_yield = std::move(world5);
    ccs_scenario_yield = std::move(ccs5);
    auto [world6, ccs6] = setup_env_causes_braking_intersection_2parts();
    world_causes_braking_intersection_2parts = std::move(world6);
    ccs_causes_braking_intersection_2parts = std::move(ccs6);
    auto [world7, ccs7] = setup_env_causes_braking_intersection_3parts();
    world_causes_braking_intersection_3parts = std::move(world7);
    ccs_causes_braking_intersection_3parts = std::move(ccs7);
    auto [world8, ccs8] = setup_env_causes_braking_intersection_simple();
    world_causes_braking_intersection_simple = std::move(world8);
    ccs_causes_braking_intersection_simple = std::move(ccs8);
}

TestEnvironments::Environment TestEnvironments::setup_env_one() {
    size_t id_l1 = id_lanelet_one;
    auto left_border_l1 = std::vector<vertex>{{0, 2}, {10, 2}, {20, 2}, {30, 2}, {40, 2}, {50, 2}};
    auto right_border_l1 = std::vector<vertex>{{0, -2}, {10, -2}, {20, -2}, {30, -2}, {40, -2}, {50, -2}};
    auto type_l1 = std::set<LaneletType>{};
    auto lanelet1 = std::make_shared<Lanelet>(Lanelet{id_l1, left_border_l1, right_border_l1, type_l1});

    auto road_network = std::make_shared<RoadNetwork>(std::vector{lanelet1});

    auto state_obs1 = std::make_shared<State>(time_step, 20, 2, 5, 0, 0);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(id_obstacle_one);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(5, 2));

    auto world = std::make_shared<World>("testWorldOne", time_step, road_network,
                                         std::vector<std::shared_ptr<Obstacle>>{}, std::vector{obs1}, 0.1);

    // reference path aligned with cartesian axes so that CCS coordinates are equal to cartesian coordinates
    geometry::EigenPolyline ref_path_one{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {50, 0}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path_one);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_two() {
    // Create four rectangular lanes
    auto left_border_lb = std::vector<vertex>{{10, 2}, {20, 2}};
    auto right_border_lb = std::vector<vertex>{{10, -2}, {20, -2}};
    auto lb = std::make_shared<Lanelet>(Lanelet{two_id_lb, left_border_lb, right_border_lb, {}});
    auto left_border_lt = std::vector<vertex>{{10, 6}, {20, 6}};
    auto right_border_lt = std::vector<vertex>{{10, 2}, {20, 2}};
    auto lt = std::make_shared<Lanelet>(Lanelet{two_id_lt, left_border_lt, right_border_lt, {}});
    auto left_border_rb = std::vector<vertex>{{20, 2}, {30, 2}};
    auto right_border_rb = std::vector<vertex>{{20, -2}, {30, -2}};
    auto rb = std::make_shared<Lanelet>(Lanelet{two_id_rb, left_border_rb, right_border_rb, {}});
    auto left_border_rt = std::vector<vertex>{{20, 6}, {30, 6}};
    auto right_border_rt = std::vector<vertex>{{20, 2}, {30, 2}};
    auto rt = std::make_shared<Lanelet>(Lanelet{two_id_rt, left_border_rt, right_border_rt, {}});

    // Set adjacencies
    lb->setLeftAdjacent(lt, false);
    lt->setRightAdjacent(lb, false);
    rb->setLeftAdjacent(rt, false);
    rt->setRightAdjacent(rb, false);

    // Set predecessors and successors
    lb->addSuccessor(rb);
    lt->addSuccessor(rt);
    rb->addPredecessor(lb);
    rt->addPredecessor(lt);

    // Set types
    lb->addLaneletType(LaneletType::mainCarriageWay);
    lt->addLaneletType(LaneletType::mainCarriageWay);
    rb->addLaneletType(LaneletType::mainCarriageWay);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{lb, lt, rb, rt});

    auto state_obs1 = std::make_shared<State>(time_step, 25, 0, 5, 0, 0);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(two_id_obstacle);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world =
        std::make_shared<World>("testWorldTwo", time_step, road_network, std::vector<std::shared_ptr<Obstacle>>{},
                                std::vector<std::shared_ptr<Obstacle>>{obs1}, 0.1);

    // reference path aligned with cartesian axes so that CCS coordinates are equal to cartesian coordinates
    geometry::EigenPolyline ref_path_one{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {50, 0}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path_one);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_cut_in() {
    // Create four rectangular lanes
    auto left_border_l = std::vector<vertex>{{10, 6}, {40, 6}};
    auto right_border_l = std::vector<vertex>{{10, 2}, {40, 2}};
    auto left = std::make_shared<Lanelet>(Lanelet{cut_in_id_l, left_border_l, right_border_l, {}});
    auto left_border_r = std::vector<vertex>{{10, 2}, {40, 2}};
    auto right_border_r = std::vector<vertex>{{10, -2}, {40, -2}};
    auto right = std::make_shared<Lanelet>(Lanelet{cut_in_id_r, left_border_r, right_border_r, {}});

    // Set adjacencies
    right->setLeftAdjacent(left, false);
    left->setRightAdjacent(right, false);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{left, right});

    auto state_obs_cutting = std::make_shared<State>(time_step, 28, 2, 5, 0, 0.5);
    auto obs_cutting = std::make_shared<Obstacle>();
    obs_cutting->setId(cut_in_id_obs_cutting);
    obs_cutting->setObstacleRole(ObstacleRole::DYNAMIC);
    obs_cutting->setObstacleType(ObstacleType::car);
    obs_cutting->setSensorParameters(SensorParameters{250.0, 250.0});
    obs_cutting->setCurrentState(state_obs_cutting);
    obs_cutting->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto state_obs_not_cutting = std::make_shared<State>(time_step, 22, 0, 5, 0, 0.01);
    auto obs_not_cutting = std::make_shared<Obstacle>();
    obs_not_cutting->setId(cut_in_id_obs_not_cutting);
    obs_not_cutting->setObstacleRole(ObstacleRole::DYNAMIC);
    obs_not_cutting->setObstacleType(ObstacleType::car);
    obs_not_cutting->setSensorParameters(SensorParameters{250.0, 250.0});
    obs_not_cutting->setCurrentState(state_obs_not_cutting);
    obs_not_cutting->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world =
        std::make_shared<World>("testWorldCutIn", time_step, road_network, std::vector<std::shared_ptr<Obstacle>>{},
                                std::vector{obs_cutting, obs_not_cutting}, 0.1);

    // reference path aligned with cartesian axes so that CCS coordinates are equal to cartesian coordinates
    geometry::EigenPolyline ref_path_one{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {50, 0}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path_one);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_intersection_conflict_area() {
    // Create two rectangular lanes for intersection
    auto left_border_ego = std::vector<vertex>{{0, 2}, {24, 2}};
    auto right_border_ego = std::vector<vertex>{{0, -2}, {24, -2}};
    auto ego_lane = std::make_shared<Lanelet>(
        Lanelet{intersection_conflict_area_id_ego_lane, left_border_ego, right_border_ego, {}});

    auto left_border_obs = std::vector<vertex>{{14, 12}, {14, -12}};
    auto right_border_obs = std::vector<vertex>{{10, 12}, {10, -12}};
    auto obs_lane = std::make_shared<Lanelet>(
        Lanelet{intersection_conflict_area_id_obs_lane, left_border_obs, right_border_obs, {}});

    // Set types
    ego_lane->addLaneletType(LaneletType::intersection);
    obs_lane->addLaneletType(LaneletType::intersection);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{ego_lane, obs_lane});

    auto state_obs1 = std::make_shared<State>(time_step, 12, 6, 5, 0, -std::numbers::pi / 2);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(intersection_conflict_area_id_obstacle);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto state_obs2 = std::make_shared<State>(time_step, 12, 2, 5, 0, -std::numbers::pi / 2);
    auto obs2 = std::make_shared<Obstacle>();
    obs2->setId(intersection_conflict_area_id_obstacle_intersecting);
    obs2->setObstacleRole(ObstacleRole::DYNAMIC);
    obs2->setObstacleType(ObstacleType::car);
    obs2->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs2->setSensorParameters(SensorParameters{250.0, 250.0});
    obs2->setCurrentState(state_obs2);
    obs2->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world = std::make_shared<World>("testWorldIntersectionConflictArea", time_step, road_network,
                                         std::vector<std::shared_ptr<Obstacle>>{}, std::vector{obs1, obs2}, 0.1);

    // reference path aligned with cartesian axes so that CCS coordinates are equal to cartesian coordinates
    geometry::EigenPolyline ref_path_one{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {50, 0}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path_one);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_causes_braking_intersection_2parts() {
    // Create two rectangular lanes for intersection
    auto left_border_ego = std::vector<vertex>{{5, 2}, {12, 9}, {19, 2}};
    auto right_border_ego = std::vector<vertex>{{5, -10}, {12, -3}, {19, -10}};
    auto ego_lane = std::make_shared<Lanelet>(
        Lanelet{causes_braking_intersection_2parts_id_ego_lane, left_border_ego, right_border_ego, {}});

    auto left_border_obs = std::vector<vertex>{{14, 12}, {14, -12}};
    auto right_border_obs = std::vector<vertex>{{10, 12}, {10, -12}};
    auto obs_lane = std::make_shared<Lanelet>(
        Lanelet{causes_braking_intersection_2parts_id_obs_lane, left_border_obs, right_border_obs, {}});

    // Set types
    ego_lane->addLaneletType(LaneletType::intersection);
    obs_lane->addLaneletType(LaneletType::intersection);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{ego_lane, obs_lane});

    auto state_obs1 = std::make_shared<State>(time_step, 12, 12, 5, -2, -std::numbers::pi / 2);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(causes_braking_intersection_id_obstacle);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world = std::make_shared<World>("testWorldCausesBrakingIntersection2Parts", time_step, road_network,
                                         std::vector<std::shared_ptr<Obstacle>>{},
                                         std::vector<std::shared_ptr<Obstacle>>{obs1}, 0.1);

    geometry::EigenPolyline ref_path{{8, -3}, {9, -2},  {10, -1}, {11, 0}, {12, 1},
                                     {13, 0}, {14, -1}, {15, -2}, {16, -3}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_causes_braking_intersection_3parts() {
    // Create two rectangular lanes for intersection
    auto left_border_ego = std::vector<vertex>{{5, 2}, {12, 9}, {19, 2}};
    auto right_border_ego = std::vector<vertex>{{5, -10}, {12, -3}, {19, -10}};
    auto ego_lane = std::make_shared<Lanelet>(
        Lanelet{causes_braking_intersection_3parts_id_ego_lane, left_border_ego, right_border_ego, {}});

    auto left_border_obs = std::vector<vertex>{{14, 12}, {14, -12}};
    auto right_border_obs = std::vector<vertex>{{10, 12}, {10, -12}};
    auto obs_lane = std::make_shared<Lanelet>(
        Lanelet{causes_braking_intersection_3parts_id_obs_lane, left_border_obs, right_border_obs, {}});

    // Set types
    ego_lane->addLaneletType(LaneletType::intersection);
    obs_lane->addLaneletType(LaneletType::intersection);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{ego_lane, obs_lane});

    auto state_obs1 = std::make_shared<State>(time_step, 12, 12, 5, -2, -std::numbers::pi / 2);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(causes_braking_intersection_id_obstacle);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world = std::make_shared<World>("testWorldCausesBrakingIntersection3Parts", time_step, road_network,
                                         std::vector<std::shared_ptr<Obstacle>>{},
                                         std::vector<std::shared_ptr<Obstacle>>{obs1}, 0.1);

    geometry::EigenPolyline ref_path{{8, -1}, {9, 0}, {10, 1}, {11, 2}, {12, 3}, {13, 2}, {14, 1}, {15, 0}, {16, -1}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_causes_braking_intersection_simple() {
    // Create two rectangular lanes for intersection
    auto left_border_ego = std::vector<vertex>{{0, 2}, {24, 2}};
    auto right_border_ego = std::vector<vertex>{{0, -2}, {24, -2}};
    auto ego_lane = std::make_shared<Lanelet>(
        Lanelet{causes_braking_intersection_simple_id_ego_lane, left_border_ego, right_border_ego, {}});

    auto left_border_obs = std::vector<vertex>{{14, 12}, {14, -12}};
    auto right_border_obs = std::vector<vertex>{{10, 12}, {10, -12}};
    auto obs_lane = std::make_shared<Lanelet>(
        Lanelet{causes_braking_intersection_simple_id_obs_lane, left_border_obs, right_border_obs, {}});

    // Set types
    ego_lane->addLaneletType(LaneletType::intersection);
    obs_lane->addLaneletType(LaneletType::intersection);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{ego_lane, obs_lane});

    auto state_obs1 = std::make_shared<State>(time_step, 12, 12, 5, -2, -std::numbers::pi / 2);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(causes_braking_intersection_id_obstacle);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world = std::make_shared<World>("testWorldCausesBrakingIntersectionSimple", time_step, road_network,
                                         std::vector<std::shared_ptr<Obstacle>>{},
                                         std::vector<std::shared_ptr<Obstacle>>{obs1}, 0.1);

    // reference path aligned with cartesian axes so that CCS coordinates are equal to cartesian coordinates
    geometry::EigenPolyline ref_path_one{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {50, 0}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path_one);
    return {world, ccs};
}

TestEnvironments::Environment TestEnvironments::setup_env_from_scenario_yield() {

    auto pathToTestFile = TestUtilityFunction::getScenarioDirectory() + "/original/ZAM_Yield-1_1_T-1.xml";
    const auto &[obstacles, roadNetwork, timeStepSize, planningProblems] =
        InputUtils::getDataFromCommonRoad(pathToTestFile);
    auto world = std::make_shared<World>(World("testWorldYield", time_step, roadNetwork,
                                               std::vector<std::shared_ptr<Obstacle>>{obstacles.at(0), obstacles.at(1)},
                                               {}, timeStepSize));

    geometry::EigenPolyline ref_path_ego{
        {44.2499, -40.78},   {44.2499, -40.77},   {44.2499, -40.76},   {44.2499, -40.75},   {44.2499, -39.7616},
        {44.2499, -38.7733}, {44.2499, -37.7849}, {44.2499, -36.7965}, {44.2499, -35.8081}, {44.2499, -34.8198},
        {44.2499, -33.8314}, {44.2499, -32.843},  {44.2499, -31.8547}, {44.2499, -30.8663}, {44.2499, -29.8779},
        {44.2499, -28.8895}, {44.2499, -27.9012}, {44.2499, -26.9128}, {44.2499, -25.9244}, {44.2499, -24.936},
        {44.2499, -23.9477}, {44.2499, -22.9593}, {44.2499, -21.9709}, {44.2499, -20.9826}, {44.2499, -19.9942},
        {44.2499, -19.0058}, {44.2499, -18.0174}, {44.2499, -17.0291}, {44.2499, -16.0407}, {44.2499, -15.0523},
        {44.2499, -14.064},  {44.2499, -13.0756}, {44.2499, -12.0872}, {44.2499, -11.0988}, {44.2499, -10.1105},
        {44.2499, -9.12209}, {44.2499, -8.13372}, {44.2499, -7.14535}, {44.2499, -6.15698}, {44.2499, -5.1686},
        {44.2499, -4.18023}, {44.2499, -3.19186}, {44.2499, -2.20349}, {44.2499, -1.21512}, {44.2499, -0.226744},
        {44.2499, 0.761628}, {44.2499, 1.75},     {44.2499, 2.73837},  {44.2499, 3.72674},  {44.2499, 4.71512},
        {44.25, 5.70349},    {44.25, 6.69186},    {44.25, 7.68023},    {44.25, 8.6686},     {44.25, 9.65698},
        {44.25, 10.6453},    {44.25, 11.6337},    {44.25, 12.6221},    {44.25, 13.6105},    {44.25, 14.5988},
        {44.25, 15.5872},    {44.25, 16.5756},    {44.25, 17.564},     {44.25, 18.5523},    {44.25, 19.5407},
        {44.25, 20.5291},    {44.25, 21.5174},    {44.25, 22.5058},    {44.25, 23.4942},    {44.25, 24.4826},
        {44.25, 25.4709},    {44.25, 26.4593},    {44.25, 27.4477},    {44.25, 28.436},     {44.25, 29.4244},
        {44.25, 30.4128},    {44.25, 31.4012},    {44.25, 32.3895},    {44.25, 33.3779},    {44.25, 34.3663},
        {44.25, 35.3547},    {44.25, 36.343},     {44.25, 37.3314},    {44.25, 38.3198},    {44.25, 39.3081},
        {44.25, 40.2965},    {44.25, 41.2849},    {44.25, 42.2733},    {44.25, 43.2616},    {44.25, 44.25},
        {44.25, 44.26},      {44.25, 44.27}};
    auto ccs = std::make_shared<geometry::CurvilinearCoordinateSystem>(ref_path_ego);
    return {world, ccs};
}
