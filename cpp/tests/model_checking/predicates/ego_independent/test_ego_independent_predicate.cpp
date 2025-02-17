#include "test_ego_independent_predicate.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::model_checking::predicates::ego_independent;

using reach_flow::sets::BaseSet;
using testing::Return;

class MockCommonRoadPredicate final : public CommonRoadPredicate {
  public:
    MockCommonRoadPredicate() : CommonRoadPredicate(false) {}

    MOCK_METHOD(bool, booleanEvaluation,
                (size_t timeStep, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacleK,
                 const std::shared_ptr<Obstacle> &obstacleP,
                 const std::vector<std::string> &additionalFunctionParameters, bool setBased),
                (override));
    MOCK_METHOD(double, robustEvaluation,
                (size_t timeStep, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacleK,
                 const std::shared_ptr<Obstacle> &obstacleP,
                 const std::vector<std::string> &additionalFunctionParameters, bool setBased),
                (override));
    MOCK_METHOD(Constraint, constraintEvaluation,
                (size_t timeStep, const std::shared_ptr<World> &world, const std::shared_ptr<Obstacle> &obstacleK,
                 const std::shared_ptr<Obstacle> &obstacleP,
                 const std::vector<std::string> &additionalFunctionParameters, bool setBased),
                (override));
};

EgoIndependentPredicateTest::EgoIndependentPredicateTest() : base_set{{0, 0, 50, 5}, {0, 0, 4, 1}} {}

TEST_F(EgoIndependentPredicateTest, Positive) {
    auto mock_predicate = std::make_unique<MockCommonRoadPredicate>();
    EXPECT_CALL(*mock_predicate, booleanEvaluation(TestEnvironments::time_step, test_envs.world_one,
                                                   test_envs.world_one->findObstacle(test_envs.id_obstacle_one),
                                                   testing::_, additional_params, false))
        .Times(2)
        .WillOnce(Return(true))
        .WillOnce(Return(false));
    const auto pred = std::make_unique<EgoIndependentPredicate>(false, std::move(mock_predicate),
                                                                TestEnvironments::id_obstacle_one, additional_params);
    const auto restricted =
        pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_one, test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    const auto &restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set.v_lat_max());

    const auto restricted2 =
        pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_one, test_envs.ccs_one);
    EXPECT_TRUE(restricted2.empty());
}

TEST_F(EgoIndependentPredicateTest, Negative) {
    auto mock_predicate = std::make_unique<MockCommonRoadPredicate>();
    EXPECT_CALL(*mock_predicate, booleanEvaluation(TestEnvironments::time_step, test_envs.world_one,
                                                   test_envs.world_one->findObstacle(test_envs.id_obstacle_one),
                                                   testing::_, additional_params, false))
        .Times(2)
        .WillOnce(Return(false))
        .WillOnce(Return(true));
    const auto pred = std::make_unique<EgoIndependentPredicate>(true, std::move(mock_predicate),
                                                                TestEnvironments::id_obstacle_one, additional_params);
    const auto restricted =
        pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_one, test_envs.ccs_one);
    // Splitting is not necessary for this predicate
    ASSERT_EQ(restricted.size(), 1);
    const auto &restricted_node = restricted.at(0);
    // Restricted node should be unchanged
    EXPECT_EQ(restricted_node.position_rectangle(), base_set.position_rectangle());
    EXPECT_EQ(restricted_node.v_lon_min(), base_set.v_lon_min());
    EXPECT_EQ(restricted_node.v_lon_max(), base_set.v_lon_max());
    EXPECT_EQ(restricted_node.v_lat_min(), base_set.v_lat_min());
    EXPECT_EQ(restricted_node.v_lat_max(), base_set.v_lat_max());

    const auto restricted2 =
        pred->restrict_base_set(TestEnvironments::time_step, base_set, test_envs.world_one, test_envs.ccs_one);
    EXPECT_TRUE(restricted2.empty());
}
