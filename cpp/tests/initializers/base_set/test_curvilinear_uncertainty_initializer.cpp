#include "test_curvilinear_uncertainty_initializer.hpp"

using namespace reach_flow::initializers::base_set;

TEST_F(CurvilinearUncertaintyInitializerTest, ConstructorThrows) {
    EXPECT_THROW((CurvilinearUncertaintyInitializerBase{ccs, -5}), std::invalid_argument);
    EXPECT_THROW((CurvilinearUncertaintyInitializerBase{ccs, 0}), std::invalid_argument);
}

TEST_F(CurvilinearUncertaintyInitializerTest, CreateInitialBaseSet) {
    auto base_set = initializer_base.create_initial_base_set(initial_state);

    EXPECT_NEAR(base_set.p_lon_min(), y_pos - pos_uncertainty, tolerance);
    EXPECT_NEAR(base_set.p_lon_max(), y_pos + pos_uncertainty, tolerance);
    EXPECT_NEAR(base_set.p_lat_min(), -x_pos - pos_uncertainty, tolerance);
    EXPECT_NEAR(base_set.p_lat_max(), -x_pos + pos_uncertainty, tolerance);

    constexpr double sqrt_2_half = std::numbers::sqrt2 / 2;
    EXPECT_NEAR(base_set.v_lon_min(), sqrt_2_half * velocity - v_uncertainty, tolerance);
    EXPECT_NEAR(base_set.v_lon_max(), sqrt_2_half * velocity + v_uncertainty, tolerance);
    EXPECT_NEAR(base_set.v_lat_min(), -sqrt_2_half * velocity - v_uncertainty, tolerance);
    EXPECT_NEAR(base_set.v_lat_max(), -sqrt_2_half * velocity + v_uncertainty, tolerance);
}

TEST_F(CurvilinearUncertaintyInitializerTest, Initialize) {
    auto nodes = initializer.initialize(initial_state);
    ASSERT_EQ(nodes.size(), 1);
}
