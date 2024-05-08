#pragma once

#include "cr_reach_flow/sets/vertex.hpp"

#include <ostream>

namespace reach_flow::sets {
struct Rectangle {
    double x_min;
    double y_min;
    double x_max;
    double y_max;

    [[nodiscard]] double length() const { return x_max - x_min; };

    [[nodiscard]] double width() const { return y_max - y_min; };

    [[nodiscard]] Vertex center() const {
        auto x = (x_max + x_min) / 2;
        auto y = (y_max + y_min) / 2;
        return {x, y};
    };

    [[nodiscard]] double diagonal() const;

    [[nodiscard]] double diagonal_squared() const;

    [[nodiscard]] bool intersects(const Rectangle &other) const {
        return x_max >= other.x_min && x_min <= other.x_max && y_max >= other.y_min && y_min <= other.y_max;
    }

    bool operator==(const Rectangle &other) const {
        return x_min == other.x_min && y_min == other.y_min && x_max == other.x_max && y_max == other.y_max;
    }
};

inline std::ostream &operator<<(std::ostream &os, const Rectangle &rectangle) {
    os << "Rectangle{" << rectangle.x_min << ", " << rectangle.y_min << ", " << rectangle.x_max << ", "
       << rectangle.y_max << "}";
    return os;
}
} // namespace reach_flow::sets
