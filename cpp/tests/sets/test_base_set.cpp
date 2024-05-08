#include "test_base_set.hpp"

#include "cr_reach_flow/sets/rectangle.hpp"

using namespace reach_flow::sets;

void BaseSetTest::SetUp() { base_set = BaseSet(Polygon{0, 0, 5, 10}, Polygon{7, -5, 15, 5}); }

TEST_F(BaseSetTest, ConvexUnion) {
    auto base_set_2 = BaseSet(Polygon{-1, 3, 6, 16}, Polygon{8, -4, 14, 4});
    auto unified = BaseSet::convex_union({base_set, base_set_2});
    EXPECT_EQ(unified.position_rectangle(), Rectangle(-1, 7, 6, 15));
    EXPECT_EQ(unified.lon_polygon().bounding_box(), Rectangle(-1, 0, 6, 16));
    EXPECT_EQ(unified.lat_polygon().bounding_box(), Rectangle(7, -5, 15, 5));
}

TEST_F(BaseSetTest, PositionRectangle) { EXPECT_EQ(base_set.position_rectangle(), Rectangle(0, 7, 5, 15)); }

TEST_F(BaseSetTest, Limits) {
    EXPECT_EQ(base_set.p_lon_min(), 0);
    EXPECT_EQ(base_set.p_lon_max(), 5);
    EXPECT_EQ(base_set.v_lon_min(), 0);
    EXPECT_EQ(base_set.v_lon_max(), 10);
    EXPECT_EQ(base_set.p_lat_min(), 7);
    EXPECT_EQ(base_set.p_lat_max(), 15);
    EXPECT_EQ(base_set.v_lat_min(), -5);
    EXPECT_EQ(base_set.v_lat_max(), 5);
}

TEST_F(BaseSetTest, Clamps) {
    base_set.clamp_p_lon_min(1);
    ASSERT_EQ(base_set.position_rectangle(), Rectangle(1, 7, 5, 15));
    base_set.clamp_p_lon_max(4);
    ASSERT_EQ(base_set.position_rectangle(), Rectangle(1, 7, 4, 15));
    base_set.clamp_p_lat_min(8);
    ASSERT_EQ(base_set.position_rectangle(), Rectangle(1, 8, 4, 15));
    base_set.clamp_p_lat_max(20);
    ASSERT_EQ(base_set.position_rectangle(), Rectangle(1, 8, 4, 15));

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
    EXPECT_EQ(base_set.p_lon_max(), 5);
    base_set.clamp_p_lon_max(-std::numeric_limits<double>::infinity());
    EXPECT_TRUE(base_set.empty());
}
