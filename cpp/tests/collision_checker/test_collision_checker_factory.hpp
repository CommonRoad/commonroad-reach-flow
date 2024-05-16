#pragma once

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include <geometry/curvilinear_coordinate_system.h>
#include <gtest/gtest.h>

#include <memory>

class CollisionCheckerFactoryTest : public testing::Test {
  protected:
    reach_flow::collision_checker::CollisionCheckerFactory factory{2, 1};

    // This CCS rotates the coordinate system by 90 degrees counter-clockwise
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> ccs =
        std::make_shared<geometry::CurvilinearCoordinateSystem>(
            geometry::EigenPolyline{{0, -100}, {0, 0}, {0, 100}, {0, 200}});

    reach_flow::collision_checker::CollisionCheckerFactory::Polyline polyline_0_0{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    std::shared_ptr<collision::RectangleAABB> should_collide_0_0 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{3, 3});
    std::shared_ptr<collision::RectangleAABB> ccs_should_collide_0_0 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{103, -3});
    std::shared_ptr<collision::RectangleAABB> should_not_collide_0_0 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{-10, -10});
    std::shared_ptr<collision::RectangleAABB> ccs_should_not_collide_0_0 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{90, 10});

    reach_flow::collision_checker::CollisionCheckerFactory::Polyline polyline_10_100{
        {9, 99}, {11, 99}, {11, 101}, {9, 101}};
    std::shared_ptr<collision::RectangleAABB> should_collide_10_100 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{13, 103});
    std::shared_ptr<collision::RectangleAABB> ccs_should_collide_10_100 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{203, -13});
    std::shared_ptr<collision::RectangleAABB> should_not_collide_10_100 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{10, 110});
    std::shared_ptr<collision::RectangleAABB> ccs_should_not_collide_10_100 =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{210, -10});

    reach_flow::collision_checker::CollisionCheckerFactory::Polyline bad_for_ccs{
        {3, 10}, {-10, -3}, {-3, -10}, {10, 3}};
    std::shared_ptr<collision::RectangleAABB> should_collide_bad_for_ccs =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{100, 0});
    std::shared_ptr<collision::RectangleAABB> collides_if_not_rasterized =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{106, 12});
    std::shared_ptr<collision::RectangleAABB> should_not_collide_bad_for_ccs =
        std::make_shared<collision::RectangleAABB>(1, 1, Eigen::Vector2d{120, 20});
};
