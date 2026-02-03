#include "test_line.hpp"

#include <boost/polygon/point_concept.hpp>
#include <gmock/gmock.h>
#include <random>

using namespace reach_flow::sets;

TEST_F(LineTest, GetYFromX_Horizontal) {
    std::vector<double> xs(100);
    double start = -50;
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(Line::EPS, 1.0);
    double step = dist(gen);

    std::generate(xs.begin(), xs.end(), [=, i = 0]() mutable { return start + i++ * step; });

    std::vector<double> ys(xs.size());
    std::ranges::transform(xs, ys.begin(), [&](double x) { return line_horizontal.get_y_from_x(x); });
    for (double y : ys) {
        EXPECT_EQ(y, 1);
    }
}

TEST_F(LineTest, GetYFromX_Vertical) {
    std::vector<double> xs(100);
    double start = -50;
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(Line::EPS, 1.0);
    double step = dist(gen);

    std::generate(xs.begin(), xs.end(), [=, i = 0]() mutable { return start + i++ * step; });

    std::vector<double> ys(xs.size());
    std::ranges::transform(xs, ys.begin(), [&](double x) { return line_vertical.get_y_from_x(x); });
    double y0 = line_vertical.get_y_from_x(xs[0]);
    for (double y : ys) {
        EXPECT_EQ(y, y0);
    }
}

TEST_F(LineTest, GetXFromY_Horizontal) {
    std::vector<double> ys(100);
    double start = -50;
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(Line::EPS, 1.0);
    double step = dist(gen);

    std::generate(ys.begin(), ys.end(), [=, i = 0]() mutable { return start + i++ * step; });

    std::vector<double> xs(ys.size());
    std::ranges::transform(ys, xs.begin(), [&](double y) { return line_horizontal.get_x_from_y(y); });
    double x0 = line_horizontal.get_x_from_y(ys[0]);
    for (double x : xs) {
        EXPECT_EQ(x, x0);
    }
}

TEST_F(LineTest, GetXFromY_Vertical) {
    std::vector<double> ys(100);
    double start = -50;
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(Line::EPS, 1.0);
    double step = dist(gen);

    std::generate(ys.begin(), ys.end(), [=, i = 0]() mutable { return start + i++ * step; });

    std::vector<double> xs(ys.size());
    std::ranges::transform(ys, xs.begin(), [&](double y) { return line_vertical.get_x_from_y(y); });
    for (double x : xs) {
        EXPECT_EQ(x, 1);
    }
}

TEST_F(LineTest, GetXFromY_Y_eq_X) {
    std::vector<double> xs(100);
    double start = -50;
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(Line::EPS, 1.0);
    double step = dist(gen);

    std::generate(xs.begin(), xs.end(), [=, i = 0]() mutable { return start + i++ * step; });

    std::vector<double> ys(xs.size());
    std::ranges::transform(xs, ys.begin(), [&](double x) { return line_y_eq_x.get_x_from_y(x); });
    for (int i = 0; i < xs.size(); ++i) {
        EXPECT_EQ(xs[i], ys[i]);
    }
}

TEST_F(LineTest, GetYFromX_Y_eq_X) {
    std::vector<double> ys(100);
    double start = -50;
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(Line::EPS, 1.0);
    double step = dist(gen);

    std::generate(ys.begin(), ys.end(), [=, i = 0]() mutable { return start + i++ * step; });

    std::vector<double> xs(ys.size());
    std::ranges::transform(ys, xs.begin(), [&](double y) { return line_y_eq_x.get_y_from_x(y); });
    for (int i = 0; i < xs.size(); ++i) {
        EXPECT_EQ(xs[i], ys[i]);
    }
}

TEST(LineAndPolygon, IntersectionPointResultCorrect) {
    Line line{0, 1, 0}; // y = 0
    geometry::EigenPolyline polygon_border{{0, 1}, {0, 2}, {8, 2}, {8, -1}, {6, 1}, {4, -1}, {3, 0}, {2, -1}};
    BoostPolygon polygon;
    polygon.outer().reserve(polygon_border.size());
    for (const auto &p : polygon_border) {
        polygon.outer().emplace_back(Vertex{p.x(), p.y()});
    }
    const auto &res = line.get_intersection_points_with_polygon(polygon);
    bool res_sorted_gt = std::ranges::is_sorted(res.begin(), res.end(), [](const auto &v1, const auto &v2) {
        if (v1.x != v2.x) {
            return v1.x > v2.x;
        }
        return v1.y > v2.y;
    });
    bool res_sorted_lt = std::ranges::is_sorted(res.begin(), res.end(), [](const auto &v1, const auto &v2) {
        if (v1.x != v2.x) {
            return v1.x < v2.x;
        }
        return v1.y < v2.y;
    });
    EXPECT_TRUE(res_sorted_lt || res_sorted_gt);

    std::set<Vertex> expected_intersection_points{{1, 0}, {3, 0}, {5, 0}, {7, 0}, {8, 0}};
    std::set<Vertex> res_set;
    res_set.insert(res.begin(), res.end());
    EXPECT_EQ(res_set, expected_intersection_points);
}

TEST(LineAndPolygon, SegmentsCrossPolygonResultCorrect) {
    Line line{0, 1, 0}; // y = 0
    geometry::EigenPolyline polygon_border{{0, 1}, {0, 2}, {8, 2}, {8, -1}, {6, 1}, {4, -1}, {3, 0}, {2, -1}};
    const auto &res = line.get_segments_inside_polygon_border(polygon_border);
    std::set<BoostSegment> expected_segments{{{1, 0}, {5, 0}}, {{7, 0}, {8, 0}}};
    std::set<BoostSegment> res_set;
    res_set.insert(res.begin(), res.end());
    EXPECT_EQ(res_set, expected_segments);
}

TEST(LineConstruction, ConstructFromPointAndNormalVertical) {
    Line line{{0, 0}, {1, 0}}; // a vertical line through the origin
    EXPECT_NE(line.get_a(), 0);
    EXPECT_EQ(line.get_b(), 0);
    EXPECT_EQ(line.get_c(), 0);
}

TEST(LineConstruction, ConstructFromPointAndNormalHorizontal) {
    Line line{{0, 0}, {0, 1}}; // a horizontal line through the origin
    EXPECT_EQ(line.get_a(), 0);
    EXPECT_NE(line.get_b(), 0);
    EXPECT_EQ(line.get_c(), 0);
}

TEST(LineConstruction, ConstructFromPointAndNormalDiagonal) {
    Line line{{0, 0}, {1, 1}}; // y = -x
    // point (0, 0) is on the line
    EXPECT_EQ(line.get_a() * 0 + line.get_b() * 0 + line.get_c(), 0);
    // point (1, -1) is on the line
    EXPECT_EQ(line.get_a() * 1 + line.get_b() * (-1) + line.get_c(), 0);
    // point (-1, 1) is on the line
    EXPECT_EQ(line.get_a() * (-1) + line.get_b() * 1 + line.get_c(), 0);
}
