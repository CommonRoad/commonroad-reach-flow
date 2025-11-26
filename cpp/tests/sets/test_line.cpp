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
    std::ranges::transform(xs, ys.begin(), [&](double x) { return line_y_eq_x.get_y_from_x(x); });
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
    std::ranges::transform(ys, xs.begin(), [&](double y) { return line_y_eq_x.get_x_from_y(y); });
    for (int i = 0; i < xs.size(); ++i) {
        EXPECT_EQ(xs[i], ys[i]);
    }
}
