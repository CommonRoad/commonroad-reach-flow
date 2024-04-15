#include "test_base_set.hpp"

void BaseSetTest::SetUp() {
    auto polygon_lon = std::make_shared<reach_flow::Polygon>(0, 0, 5, 10);
    auto polygon_lat = std::make_shared<reach_flow::Polygon>(7, -5, 15, 5);
    base_set = reach_flow::BaseSet(polygon_lon, polygon_lat);
}

TEST_F(BaseSetTest, PositionRectangle) {
    ASSERT_EQ(base_set.position_rectangle(), std::make_tuple(0, 7, 5, 15));
}

TEST_F(BaseSetTest, Limits) {
    ASSERT_EQ(base_set.p_lon_min(), 0);
    ASSERT_EQ(base_set.p_lon_max(), 5);
    ASSERT_EQ(base_set.v_lon_min(), 0);
    ASSERT_EQ(base_set.v_lon_max(), 10);
    ASSERT_EQ(base_set.p_lat_min(), 7);
    ASSERT_EQ(base_set.p_lat_max(), 15);
    ASSERT_EQ(base_set.v_lat_min(), -5);
    ASSERT_EQ(base_set.v_lat_max(), 5);
}

TEST_F(BaseSetTest, Clamps) {
    base_set.clamp_p_lon_min(1);
    ASSERT_EQ(base_set.position_rectangle(), std::make_tuple(1, 7, 5, 15));
    base_set.clamp_p_lon_max(4);
    ASSERT_EQ(base_set.position_rectangle(), std::make_tuple(1, 7, 4, 15));
    base_set.clamp_p_lat_min(8);
    ASSERT_EQ(base_set.position_rectangle(), std::make_tuple(1, 8, 4, 15));
    base_set.clamp_p_lat_max(20);
    ASSERT_EQ(base_set.position_rectangle(), std::make_tuple(1, 8, 4, 15));

    base_set.clamp_v_lon_min(1);
    ASSERT_EQ(base_set.v_lon_min(), 1);
    base_set.clamp_v_lon_max(4);
    ASSERT_EQ(base_set.v_lon_max(), 4);
    base_set.clamp_v_lat_min(-7);
    ASSERT_EQ(base_set.v_lat_min(), -5);
    base_set.clamp_v_lat_max(3);
    ASSERT_EQ(base_set.v_lat_max(), 3);
}

TEST_F(BaseSetTest, InfiniteClamps) {
    base_set.clamp_p_lon_max(std::numeric_limits<double>::infinity());
    ASSERT_EQ(base_set.p_lon_max(), 5);
    base_set.clamp_p_lon_max(-std::numeric_limits<double>::infinity());
    ASSERT_TRUE(base_set.empty());
}
