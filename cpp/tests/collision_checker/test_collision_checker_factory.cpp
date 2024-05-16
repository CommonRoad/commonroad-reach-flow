#include "test_collision_checker_factory.hpp"

TEST_F(CollisionCheckerFactoryTest, StaticCART) {
    auto collision_checker = factory.create_cartesian_collision_checker({polyline_0_0, polyline_10_100}, {});
    EXPECT_TRUE(collision_checker->collide(should_collide_0_0));
    EXPECT_FALSE(collision_checker->collide(should_not_collide_0_0));
    EXPECT_TRUE(collision_checker->collide(should_collide_10_100));
    EXPECT_FALSE(collision_checker->collide(should_not_collide_10_100));
}

TEST_F(CollisionCheckerFactoryTest, DynamicCART) {
    auto collision_checker =
        factory.create_cartesian_collision_checker({}, {{0, {polyline_0_0}}, {2, {polyline_10_100}}});

    auto sliced = collision_checker->timeSlice(0);
    EXPECT_TRUE(sliced->collide(should_collide_0_0));
    EXPECT_FALSE(sliced->collide(should_collide_10_100));

    sliced = collision_checker->timeSlice(1);
    EXPECT_FALSE(sliced->collide(should_collide_0_0));
    EXPECT_FALSE(sliced->collide(should_collide_10_100));

    sliced = collision_checker->timeSlice(2);
    EXPECT_FALSE(sliced->collide(should_collide_0_0));
    EXPECT_TRUE(sliced->collide(should_collide_10_100));
}

TEST_F(CollisionCheckerFactoryTest, StaticCVLN) {
    auto collision_checker = factory.create_curvilinear_collision_checker({polyline_0_0, polyline_10_100}, {}, ccs);
    EXPECT_TRUE(collision_checker->collide(ccs_should_collide_0_0));
    EXPECT_FALSE(collision_checker->collide(ccs_should_not_collide_0_0));
    EXPECT_TRUE(collision_checker->collide(ccs_should_collide_10_100));
    EXPECT_FALSE(collision_checker->collide(ccs_should_not_collide_10_100));
}

TEST_F(CollisionCheckerFactoryTest, DynamicCVLN) {
    auto collision_checker =
        factory.create_curvilinear_collision_checker({}, {{0, {polyline_0_0}}, {2, {polyline_10_100}}}, ccs);

    auto sliced = collision_checker->timeSlice(0);
    EXPECT_TRUE(sliced->collide(ccs_should_collide_0_0));
    EXPECT_FALSE(sliced->collide(ccs_should_collide_10_100));

    sliced = collision_checker->timeSlice(1);
    EXPECT_FALSE(sliced->collide(ccs_should_collide_0_0));
    EXPECT_FALSE(sliced->collide(ccs_should_collide_10_100));

    sliced = collision_checker->timeSlice(2);
    EXPECT_FALSE(sliced->collide(ccs_should_collide_0_0));
    EXPECT_TRUE(sliced->collide(ccs_should_collide_10_100));
}

TEST_F(CollisionCheckerFactoryTest, StaticRasterization) {
    auto not_rasterized = factory.create_rasterized_curvilinear_collision_checker({bad_for_ccs}, {}, ccs, true);
    EXPECT_TRUE(not_rasterized->collide(should_collide_bad_for_ccs));
    EXPECT_TRUE(not_rasterized->collide(collides_if_not_rasterized));
    EXPECT_FALSE(not_rasterized->collide(should_not_collide_bad_for_ccs));

    auto rasterized_cc = factory.create_rasterized_curvilinear_collision_checker({bad_for_ccs}, {}, ccs, false);
    EXPECT_TRUE(rasterized_cc->collide(should_collide_bad_for_ccs));
    EXPECT_FALSE(rasterized_cc->collide(collides_if_not_rasterized));
    EXPECT_FALSE(rasterized_cc->collide(should_not_collide_bad_for_ccs));
}

TEST_F(CollisionCheckerFactoryTest, DynamicRasterization) {
    auto collision_checker = factory.create_rasterized_curvilinear_collision_checker(
        {}, {{0, {bad_for_ccs}}, {2, {polyline_10_100}}, {3, {bad_for_ccs}}}, ccs);

    auto sliced = collision_checker->timeSlice(0);
    EXPECT_TRUE(sliced->collide(should_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(collides_if_not_rasterized));
    EXPECT_FALSE(sliced->collide(should_not_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(ccs_should_collide_10_100));

    sliced = collision_checker->timeSlice(1);
    EXPECT_FALSE(sliced->collide(should_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(collides_if_not_rasterized));
    EXPECT_FALSE(sliced->collide(should_not_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(ccs_should_collide_10_100));

    sliced = collision_checker->timeSlice(2);
    EXPECT_FALSE(sliced->collide(should_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(collides_if_not_rasterized));
    EXPECT_FALSE(sliced->collide(should_not_collide_bad_for_ccs));
    EXPECT_TRUE(sliced->collide(ccs_should_collide_10_100));

    sliced = collision_checker->timeSlice(3);
    EXPECT_TRUE(sliced->collide(should_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(collides_if_not_rasterized));
    EXPECT_FALSE(sliced->collide(should_not_collide_bad_for_ccs));
    EXPECT_FALSE(sliced->collide(ccs_should_collide_10_100));
}
