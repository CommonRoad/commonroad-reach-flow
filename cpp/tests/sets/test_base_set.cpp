#include "test_base_set.hpp"

#include "cr_reach_flow/sets/rectangle.hpp"

using namespace reach_flow::sets;
using Rect = reach_flow::sets::Rectangle;

TEST_F(BaseSetTest, ConvexUnion) {
    auto base_set_2 = BaseSet(ReachPolygon{-1, 3, 6, 16}, ReachPolygon{8, -4, 14, 4});
    auto unified = BaseSet::convex_union({base_set, base_set_2});
    EXPECT_EQ(unified.position_rectangle(), (Rect{-1, 7, 6, 15}));
    EXPECT_EQ(unified.lon_polygon().bounding_box(), (Rect{-1, 0, 6, 16}));
    EXPECT_EQ(unified.lat_polygon().bounding_box(), (Rect{7, -5, 15, 5}));
}

TEST_F(BaseSetTest, PositionRectangle) { EXPECT_EQ(base_set.position_rectangle(), (Rect{0, 7, 5, 15})); }

TEST_F(BaseSetTest, Intersects) {
    EXPECT_TRUE(base_set.intersects(base_set));
    EXPECT_TRUE(base_set.intersects(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_TRUE(base_set.intersects(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{10, 0, 16, 5}}));
    EXPECT_TRUE(base_set.intersects(BaseSet{ReachPolygon{5, 0, 10, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_TRUE(base_set.intersects(BaseSet{ReachPolygon{5, 0, 10, 5}, ReachPolygon{15, 0, 20, 5}}));

    EXPECT_FALSE(base_set.intersects(BaseSet{ReachPolygon{6, 0, 10, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_FALSE(base_set.intersects(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{16, 0, 20, 5}}));
}

TEST_F(BaseSetTest, InteriorIntersects) {
    EXPECT_TRUE(base_set.interior_intersects(base_set));
    EXPECT_TRUE(base_set.interior_intersects(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_TRUE(base_set.interior_intersects(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{10, 0, 16, 5}}));

    EXPECT_FALSE(base_set.interior_intersects(BaseSet{ReachPolygon{5, 0, 10, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_FALSE(base_set.interior_intersects(BaseSet{ReachPolygon{5, 0, 10, 5}, ReachPolygon{15, 0, 20, 5}}));
    EXPECT_FALSE(base_set.interior_intersects(BaseSet{ReachPolygon{6, 0, 10, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_FALSE(base_set.interior_intersects(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{16, 0, 20, 5}}));
}

TEST_F(BaseSetTest, ContainsBaseSet) {
    EXPECT_TRUE(base_set.contains(base_set));
    EXPECT_TRUE(base_set.contains(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{10, 0, 15, 5}}));

    EXPECT_FALSE(base_set.contains(BaseSet{ReachPolygon{5, 0, 10, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_FALSE(base_set.contains(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{10, 0, 16, 5}}));
    EXPECT_FALSE(base_set.contains(BaseSet{ReachPolygon{6, 0, 10, 5}, ReachPolygon{10, 0, 15, 5}}));
    EXPECT_FALSE(base_set.contains(BaseSet{ReachPolygon{0, 0, 5, 5}, ReachPolygon{16, 0, 20, 5}}));
}

TEST_F(BaseSetTest, ContainsPoint) {
    EXPECT_EQ(base_set.contains(1, 2, 3, 4), base_set.contains({1, 2, 3, 4}));

    EXPECT_TRUE(base_set.contains(2, 10, 7, 0));

    EXPECT_FALSE(base_set.contains(6, 10, 7, 0));
    EXPECT_FALSE(base_set.contains(2, 16, 7, 0));
    EXPECT_FALSE(base_set.contains(2, 10, 11, 0));
    EXPECT_FALSE(base_set.contains(2, 10, 7, 6));
    EXPECT_FALSE(base_set.contains(1, 2, 3, 4));
}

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
    ASSERT_EQ(base_set.position_rectangle(), (Rect{1, 7, 5, 15}));
    base_set.clamp_p_lon_max(4);
    ASSERT_EQ(base_set.position_rectangle(), (Rect{1, 7, 4, 15}));
    base_set.clamp_p_lat_min(8);
    ASSERT_EQ(base_set.position_rectangle(), (Rect{1, 8, 4, 15}));
    base_set.clamp_p_lat_max(20);
    ASSERT_EQ(base_set.position_rectangle(), (Rect{1, 8, 4, 15}));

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
