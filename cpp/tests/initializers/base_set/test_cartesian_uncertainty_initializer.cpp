#include "test_cartesian_uncertainty_initializer.hpp"

#include "cr_reach_flow/sets/rectangle.hpp"

using namespace reach_flow::initializers::base_set;

using reach_flow::sets::Rectangle;

TEST_F(CartesianUncertaintyInitializerTest, ConstructorThrows) {
    EXPECT_THROW(CartesianUncertaintyInitializerBase{-5}, std::invalid_argument);
    EXPECT_THROW(CartesianUncertaintyInitializerBase{0}, std::invalid_argument);
}

TEST_F(CartesianUncertaintyInitializerTest, CreateInitialBaseSet) {
    auto base_set = initializer_base.create_initial_base_set(initial_state);
    EXPECT_EQ(base_set.position_rectangle(), (Rectangle{x_pos - pos_uncertainty, y_pos - pos_uncertainty,
                                                        x_pos + pos_uncertainty, y_pos + pos_uncertainty}));
    constexpr double sqrt_2_half = std::numbers::sqrt2 / 2;
    EXPECT_DOUBLE_EQ(base_set.v_lon_min(), sqrt_2_half * velocity - v_uncertainty);
    EXPECT_DOUBLE_EQ(base_set.v_lon_max(), sqrt_2_half * velocity + v_uncertainty);
    EXPECT_DOUBLE_EQ(base_set.v_lat_min(), sqrt_2_half * velocity - v_uncertainty);
    EXPECT_DOUBLE_EQ(base_set.v_lat_max(), sqrt_2_half * velocity + v_uncertainty);
}

TEST_F(CartesianUncertaintyInitializerTest, Initialize) {
    auto nodes = initializer.initialize(initial_state);
    ASSERT_EQ(nodes.size(), 1);
}
