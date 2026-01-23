#include "test_causes_braking_intersection_predicate.hpp"

using namespace reach_flow::model_checking::predicates::intersection;

#include <commonroad_cpp/roadNetwork/road_network.h>

#include <gmock/gmock.h>

#include <commonroad_cpp/geometry/rectangle.h>
#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/obstacle/state.h>
#include <gmock/gmock.h>
#include <numbers>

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

TEST_F(CausesBrakingIntersectionPredicateTest, Simple) {
    const auto &res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    EXPECT_NEAR(pos_node.p_lat_min(), 1, tolerance);
    EXPECT_EQ(pos_node.p_lat_max(), base_set.p_lat_max());
    EXPECT_EQ(pos_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(pos_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(pos_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set, test_envs.world_causes_braking_intersection_simple,
                                             test_envs.ccs_causes_braking_intersection_simple);
    EXPECT_EQ(res_neg_cart.size(), 1);
    const auto &neg_node = res_neg_cart[0];
    EXPECT_NEAR(neg_node.p_lat_max(), 1, tolerance);
    EXPECT_EQ(neg_node.p_lat_min(), base_set.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_TwoParts) {
    const auto &res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    // positional x and y ranges are not tested because calculation of them is not trivial...
    EXPECT_EQ(pos_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_2parts.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_2parts, test_envs.world_causes_braking_intersection_2parts,
                                             test_envs.ccs_causes_braking_intersection_2parts);
    EXPECT_EQ(res_neg_cart.size(), 1);
    const auto &neg_node = res_neg_cart[0];
    EXPECT_EQ(neg_node.p_lat_max(), base_set_2parts.p_lat_max());
    EXPECT_EQ(neg_node.p_lat_min(), base_set_2parts.p_lat_min());
    EXPECT_EQ(neg_node.p_lon_min(), base_set_2parts.p_lon_min());
    EXPECT_EQ(neg_node.p_lon_max(), base_set_2parts.p_lon_max());
    EXPECT_EQ(neg_node.v_lon_min(), base_set_2parts.v_lon_min());
    EXPECT_EQ(neg_node.v_lon_max(), base_set_2parts.v_lon_max());
    EXPECT_EQ(neg_node.v_lat_min(), base_set_2parts.v_lat_min());
    EXPECT_EQ(neg_node.v_lat_max(), base_set_2parts.v_lat_max());
}

TEST_F(CausesBrakingIntersectionPredicateTest, Curve_ThreeParts) {
    const auto &res_pos_cart =
        pos_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_pos_cart.size(), 1);
    const auto &pos_node = res_pos_cart[0];
    EXPECT_NEAR(pos_node.p_lon_min(), 1.5 * std::numbers::sqrt2, tolerance);
    EXPECT_NEAR(pos_node.p_lon_max(), 6.5 * std::numbers::sqrt2, tolerance);
    EXPECT_EQ(pos_node.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(pos_node.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(pos_node.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(pos_node.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(pos_node.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(pos_node.v_lat_max(), base_set_3parts.v_lat_max());

    const auto &res_neg_cart =
        neg_pred_cartesian.restrict_base_set(0, base_set_3parts, test_envs.world_causes_braking_intersection_3parts,
                                             test_envs.ccs_causes_braking_intersection_3parts);
    EXPECT_EQ(res_neg_cart.size(), 2);
    const auto &neg_node_1 = res_neg_cart[0];
    EXPECT_NEAR(neg_node_1.p_lon_max(), 2.5 * std::numbers::sqrt2, tolerance);
    EXPECT_EQ(neg_node_1.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_1.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_1.p_lon_min(), base_set_3parts.p_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_1.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_1.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_1.v_lat_max(), base_set_3parts.v_lat_max());
    const auto &neg_node_2 = res_neg_cart[1];
    EXPECT_NEAR(neg_node_2.p_lon_min(), 5.5 * std::numbers::sqrt2, tolerance);
    EXPECT_EQ(neg_node_2.p_lat_max(), base_set_3parts.p_lat_max());
    EXPECT_EQ(neg_node_2.p_lat_min(), base_set_3parts.p_lat_min());
    EXPECT_EQ(neg_node_2.p_lon_max(), base_set_3parts.p_lon_max());
    EXPECT_EQ(neg_node_2.v_lon_min(), base_set_3parts.v_lon_min());
    EXPECT_EQ(neg_node_2.v_lon_max(), base_set_3parts.v_lon_max());
    EXPECT_EQ(neg_node_2.v_lat_min(), base_set_3parts.v_lat_min());
    EXPECT_EQ(neg_node_2.v_lat_max(), base_set_3parts.v_lat_max());
}
