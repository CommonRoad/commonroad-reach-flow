#include <sets/test_conversion.hpp>

#include <Eigen/src/Core/Matrix.h>
#include <cr_reach_flow/sets/conversion.hpp>
#include <geometry/clcs_types.h>
#include <gtest/gtest.h>
#include <random>
using namespace reach_flow::sets;

TEST_F(CoordinateTransformationTest, ConvertPointToCartesian) {
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist_lon(0, 50);
    std::uniform_real_distribution<double> dist_lat(-3, 3);

    geometry::EigenPolyline points(100);
    for (auto &point : points) {
        double lon = dist_lon(gen);
        double lat = dist_lat(gen);
        point = {lon, lat};
    }

    // we do want to see the error from eps2
    ASSERT_LT(tolerance, ccs_eps2_little->eps2());
    ASSERT_LT(tolerance, ccs_eps2_large->eps2());

    for (const auto &point : points) {
        const auto &p_from_ccs_eps2_large = conversion::convert_point_to_cartesian(ccs_eps2_little, point);
        const auto &p_from_ccs_eps2_little = conversion::convert_point_to_cartesian(ccs_eps2_large, point);
        // The results for ccs with same reference path but only different eps2 should be the same
        EXPECT_NEAR(p_from_ccs_eps2_large.x(), p_from_ccs_eps2_little.x(), tolerance);
        EXPECT_NEAR(p_from_ccs_eps2_large.y(), p_from_ccs_eps2_little.y(), tolerance);
        // additionally, since our ccs are aligned to the Cartesian coords, the converted results should be the same
        EXPECT_NEAR(point.x(), p_from_ccs_eps2_large.x(), tolerance);
        EXPECT_NEAR(point.y(), p_from_ccs_eps2_large.y(), tolerance);
    }
}

TEST_F(CoordinateTransformationTest, ConvertListOfPointsToCartesian) {
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist_lon(0, 50);
    std::uniform_real_distribution<double> dist_lat(-3, 3);

    geometry::EigenPolyline points(100);
    for (auto &point : points) {
        double lon = dist_lon(gen);
        double lat = dist_lat(gen);
        point = {lon, lat};
    }

    // we do want to see the error from eps2
    ASSERT_LT(tolerance, ccs_eps2_little->eps2());
    ASSERT_LT(tolerance, ccs_eps2_large->eps2());

    const auto points_cartesian_little_eps2 = conversion::convert_list_of_points_to_cartesian(ccs_eps2_little, points);
    const auto points_cartesian_large_eps2 = conversion::convert_list_of_points_to_cartesian(ccs_eps2_large, points);
    EXPECT_EQ(points_cartesian_little_eps2.size(), points_cartesian_large_eps2.size());
    EXPECT_EQ(points.size(), points_cartesian_large_eps2.size());
    for (size_t i = 0; i < points_cartesian_little_eps2.size(); ++i) {
        const auto &p1 = points_cartesian_little_eps2[i];
        const auto &p2 = points_cartesian_large_eps2[i];
        const auto &point = points[i];
        // The results for ccs with same reference path but only different eps2 should be the same
        EXPECT_NEAR(p1.x(), p2.x(), tolerance);
        EXPECT_NEAR(p1.y(), p2.y(), tolerance);
        // additionally, since our ccs are aligned to the Cartesian coords, the converted results should be the same
        EXPECT_NEAR(point.x(), p1.x(), tolerance);
        EXPECT_NEAR(point.y(), p1.y(), tolerance);
    }
}

TEST_F(CoordinateTransformationTest, ConvertPointToCurvilinear) {
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist_x(0, 50);
    std::uniform_real_distribution<double> dist_y(-3, 3);

    geometry::EigenPolyline points(100);
    for (auto &point : points) {
        double x = dist_x(gen);
        double y = dist_y(gen);
        point = {x, y};
    }

    // we do want to see the error from eps2
    ASSERT_LT(tolerance, ccs_eps2_little->eps2());
    ASSERT_LT(tolerance, ccs_eps2_large->eps2());

    for (const auto &point : points) {
        const auto &p_ccs_eps2_large = conversion::convert_point_to_curvilinear(ccs_eps2_little, point);
        const auto &p_ccs_eps2_little = conversion::convert_point_to_curvilinear(ccs_eps2_large, point);
        // The results for ccs with same reference path but only different eps2 should be the same
        EXPECT_NEAR(p_ccs_eps2_large.x(), p_ccs_eps2_little.x(), tolerance);
        EXPECT_NEAR(p_ccs_eps2_large.y(), p_ccs_eps2_little.y(), tolerance);
        // additionally, since our ccs are aligned to the Cartesian coords, the converted results should be the same
        EXPECT_NEAR(point.x(), p_ccs_eps2_large.x(), tolerance);
        EXPECT_NEAR(point.y(), p_ccs_eps2_large.y(), tolerance);
    }
}

TEST_F(CoordinateTransformationTest, ConvertListOfPointsToCurvilinear) {
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist_x(0, 50);
    std::uniform_real_distribution<double> dist_y(-3, 3);

    geometry::EigenPolyline points(100);
    for (auto &point : points) {
        double x = dist_x(gen);
        double y = dist_y(gen);
        point = {x, y};
    }

    // we do want to see the error from eps2
    ASSERT_LT(tolerance, ccs_eps2_little->eps2());
    ASSERT_LT(tolerance, ccs_eps2_large->eps2());

    const auto points_ccs_little_eps2 = conversion::convert_list_of_points_to_curvilinear(ccs_eps2_little, points);
    const auto points_ccs_large_eps2 = conversion::convert_list_of_points_to_curvilinear(ccs_eps2_large, points);
    EXPECT_EQ(points_ccs_little_eps2.size(), points_ccs_large_eps2.size());
    EXPECT_EQ(points.size(), points_ccs_large_eps2.size());
    for (size_t i = 0; i < points_ccs_little_eps2.size(); ++i) {
        const auto &p1 = points_ccs_little_eps2[i];
        const auto &p2 = points_ccs_large_eps2[i];
        const auto &point = points[i];
        // The results for ccs with same reference path but only different eps2 should be the same
        EXPECT_NEAR(p1.x(), p2.x(), tolerance);
        EXPECT_NEAR(p1.y(), p2.y(), tolerance);
        // additionally, since our ccs are aligned to the Cartesian coords, the converted results should be the same
        EXPECT_NEAR(point.x(), p1.x(), tolerance);
        EXPECT_NEAR(point.y(), p1.y(), tolerance);
    }
}

TEST_F(CoordinateTransformationTest, ConvertRectangleToCartesian) {
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist_lon(0, 50);
    std::uniform_real_distribution<double> dist_lat(-3, 3);

    // we do want to see the error from eps2
    ASSERT_LT(tolerance, ccs_eps2_little->eps2());
    ASSERT_LT(tolerance, ccs_eps2_large->eps2());

    for (size_t i = 0; i < 100; ++i) {
        double lon1 = dist_lon(gen);
        double lon2 = dist_lon(gen);
        double lat1 = dist_lat(gen);
        double lat2 = dist_lat(gen);
        reach_flow::sets::Rectangle rectangle{.x_min = std::min(lon1, lon2),
                                              .y_min = std::min(lat1, lat2),
                                              .x_max = std::max(lon1, lon2),
                                              .y_max = std::max(lat1, lat2)};
        double x_min, x_max, y_min, y_max;

        const auto &rect_in_cart_from_ccs_large_eps2 =
            conversion::convert_rectangle_to_cartesian(ccs_eps2_large, rectangle);
        x_min = dist_lon.max();
        x_max = dist_lon.min();
        y_min = dist_lat.max();
        y_max = dist_lat.min();
        for (const auto &p : rect_in_cart_from_ccs_large_eps2) {
            if (p.x() < x_min)
                x_min = p.x();
            if (p.x() > x_max)
                x_max = p.x();
            if (p.y() < y_min)
                y_min = p.y();
            if (p.y() > y_max)
                y_max = p.y();
        }
        EXPECT_NEAR(x_min, rectangle.x_min, tolerance);
        EXPECT_NEAR(x_max, rectangle.x_max, tolerance);
        EXPECT_NEAR(y_min, rectangle.y_min, tolerance);
        EXPECT_NEAR(y_max, rectangle.y_max, tolerance);

        const auto &rect_in_cart_from_ccs_little_eps2 =
            conversion::convert_rectangle_to_cartesian(ccs_eps2_little, rectangle);
        x_min = dist_lon.max();
        x_max = dist_lon.min();
        y_min = dist_lat.max();
        y_max = dist_lat.min();
        for (const auto &p : rect_in_cart_from_ccs_little_eps2) {
            if (p.x() < x_min)
                x_min = p.x();
            if (p.x() > x_max)
                x_max = p.x();
            if (p.y() < y_min)
                y_min = p.y();
            if (p.y() > y_max)
                y_max = p.y();
        }
        EXPECT_NEAR(x_min, rectangle.x_min, tolerance);
        EXPECT_NEAR(x_max, rectangle.x_max, tolerance);
        EXPECT_NEAR(y_min, rectangle.y_min, tolerance);
        EXPECT_NEAR(y_max, rectangle.y_max, tolerance);
    }
}
