#include "test_causes_braking_intersection_predicate.hpp"

using namespace reach_flow::model_checking::predicates::intersection;

#include <commonroad_cpp/roadNetwork/road_network.h>

#include "commonroad_cpp/obstacle/obstacle.h"

using reach_flow::layers::semantic::regions::Region;

#include <commonroad_cpp/geometry/rectangle.h>
#include <gmock/gmock.h>

const size_t OBS_ID = 200;
const size_t TIME_STEP = 0;

std::shared_ptr<World> setup_world_simple() {
    auto left_border_obs = std::vector<vertex>{{14, 12}, {14, -12}};
    auto right_border_obs = std::vector<vertex>{{10, 12}, {10, -12}};
    auto obs_lane = std::make_shared<Lanelet>(Lanelet{0, left_border_obs, right_border_obs, {}});
    obs_lane->addLaneletType(LaneletType::intersection);

    auto road_network = std::make_shared<RoadNetwork>(std::vector{obs_lane});

    auto state_obs1 = std::make_shared<State>(TIME_STEP, 12, 12, 5, -2, -std::numbers::pi / 2);
    auto obs1 = std::make_shared<Obstacle>();
    obs1->setId(OBS_ID);
    obs1->setObstacleRole(ObstacleRole::DYNAMIC);
    obs1->setObstacleType(ObstacleType::car);
    obs1->setActuatorParameters(ActuatorParameters{50.8, 10.5});
    obs1->setSensorParameters(SensorParameters{250.0, 250.0});
    obs1->setCurrentState(state_obs1);
    obs1->setGeoShape(std::make_unique<Rectangle>(3, 2));

    auto world =
        std::make_shared<World>("testWorldSimple", TIME_STEP, road_network, std::vector<std::shared_ptr<Obstacle>>{},
                                std::vector<std::shared_ptr<Obstacle>>{obs1}, 0.1);
    return world;
}

TEST(TEST, ccsconversion) {
    const auto &world = setup_world_simple();
    const auto &obstacle = world->findObstacle(OBS_ID);
    double obs_lon = obstacle->getLonPosition(world->getRoadNetwork(), TIME_STEP);
    double obs_lat = obstacle->getLatPosition(world->getRoadNetwork(), TIME_STEP);
    double obs_x = obstacle->getStateByTimeStep(TIME_STEP)->getXPosition();
    double obs_y = obstacle->getStateByTimeStep(TIME_STEP)->getYPosition();
    const auto &obs_ccs =
        obstacle->getReferenceLane(world->getRoadNetwork(), TIME_STEP)->getCurvilinearCoordinateSystem();
    const auto &obs_pos_in_ccs = obs_ccs->convertToCurvilinearCoords(obs_x, obs_y);
    std::cout << "Obstacle position in own ccs: " << obs_lon << ", " << obs_lat << std::endl;
    std::cout << "Obstacle position in cartesian coordinate system: " << obs_x << ", " << obs_y << std::endl;
    std::cout << "Obstacle position in own ccs, converted from cartesian position: " << obs_pos_in_ccs.transpose()
              << std::endl;
}

TEST_F(CausesBrakingIntersectionPredicateTest, testest) {
    std::cout << "test: no bends" << std::endl;
    std::cout << base_set << std::endl;
    std::cout << "......positive, cartesian........" << std::endl;
    auto res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_pos_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, cartesian........" << std::endl;
    auto res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_neg_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }

    std::cout << "......positive, ccs........" << std::endl;
    auto res_pos_ccs = pos_pred_ccs.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                      test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_pos_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, ccs........" << std::endl;
    auto res_neg_ccs = neg_pred_ccs.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                                      test_envs.ccs_causes_braking_intersection_simple);
    for (auto s : res_neg_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
}

TEST_F(CausesBrakingIntersectionPredicateTest, two_parts) {
    std::cout << "test: 2 parts" << std::endl;
    std::cout << base_set_2parts << std::endl;
    std::cout << "......positive, cartesian........" << std::endl;
    auto res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_pos_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......positive, ccs........" << std::endl;
    auto res_pos_ccs =
        pos_pred_ccs.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_pos_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, cartesian........" << std::endl;
    auto res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_neg_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, ccs........" << std::endl;
    auto res_neg_ccs =
        neg_pred_ccs.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                       test_envs.ccs_causes_braking_intersection_2parts);
    for (auto s : res_neg_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
}

TEST_F(CausesBrakingIntersectionPredicateTest, three_parts) {
    std::cout << "test: 3 parts" << std::endl;
    std::cout << base_set_3parts << std::endl;
    std::cout << "......positive, cartesian........" << std::endl;
    auto res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_pos_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......positive, ccs........" << std::endl;
    auto res_pos_ccs =
        pos_pred_ccs.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                       test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_pos_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, cartesian........" << std::endl;
    auto res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_neg_cart) {
        std::cout << s.position_rectangle() << std::endl;
    }
    std::cout << "......negative, ccs........" << std::endl;
    auto res_neg_ccs =
        neg_pred_ccs.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                       test_envs.ccs_causes_braking_intersection_3parts);
    for (auto s : res_neg_ccs) {
        std::cout << s.position_rectangle() << std::endl;
    }
}
