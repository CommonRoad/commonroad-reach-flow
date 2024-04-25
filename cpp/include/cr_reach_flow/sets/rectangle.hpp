#pragma once

#include "cr_reach_flow/sets/vertex.hpp"

namespace reach_flow::sets {
struct Rectangle {
    double x_min;
    double y_min;
    double x_max;
    double y_max;

    [[nodiscard]] inline double length() const { return x_max - x_min; };

    [[nodiscard]] inline double width() const { return y_max - y_min; };

    [[nodiscard]] inline Vertex center() const {
        auto x = (x_max + x_min) / 2;
        auto y = (y_max + y_min) / 2;
        return {x, y};
    };

    [[nodiscard]] double diagonal() const;

    [[nodiscard]] double diagonal_squared() const;

    inline bool operator==(const Rectangle &other) const {
        return x_min == other.x_min && y_min == other.y_min && x_max == other.x_max && y_max == other.y_max;
    }
};
} // namespace reach_flow::sets
