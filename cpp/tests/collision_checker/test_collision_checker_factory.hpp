#pragma once

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include <geometry/curvilinear_coordinate_system.h>
#include <gtest/gtest.h>

#include <memory>

class CollisionCheckerFactoryTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    reach_flow::collision_checker::CollisionCheckerFactory factory{2, 1};

    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs;

    reach_flow::collision_checker::CollisionCheckerFactory::Polyline polyline_0_0;
    std::shared_ptr<collision::RectangleAABB> should_collide_0_0;
    std::shared_ptr<collision::RectangleAABB> ccs_should_collide_0_0;
    std::shared_ptr<collision::RectangleAABB> should_not_collide_0_0;
    std::shared_ptr<collision::RectangleAABB> ccs_should_not_collide_0_0;

    reach_flow::collision_checker::CollisionCheckerFactory::Polyline polyline_10_100;
    std::shared_ptr<collision::RectangleAABB> should_collide_10_100;
    std::shared_ptr<collision::RectangleAABB> ccs_should_collide_10_100;
    std::shared_ptr<collision::RectangleAABB> should_not_collide_10_100;
    std::shared_ptr<collision::RectangleAABB> ccs_should_not_collide_10_100;

    reach_flow::collision_checker::CollisionCheckerFactory::Polyline bad_for_ccs;
    std::shared_ptr<collision::RectangleAABB> should_collide_bad_for_ccs;
    std::shared_ptr<collision::RectangleAABB> collides_if_not_rasterized;
    std::shared_ptr<collision::RectangleAABB> should_not_collide_bad_for_ccs;
};
