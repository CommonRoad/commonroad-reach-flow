#pragma once

#include "cr_reach_flow/sets/line.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/register/box.hpp>
#include <commonroad_cpp/geometry/shape.h>

#include <memory>
#include <ostream>
#include <unordered_set>

namespace reach_flow::sets {
struct Rectangle {
    double x_min;
    double y_min;
    double x_max;
    double y_max;

    /**
     * Get the length of the rectangle (x_max - x_min).
     *
     * @return The length of the rectangle.
     */
    [[nodiscard]] double length() const { return x_max - x_min; };

    /**
     * Get the width of the rectangle (y_max - y_min).
     *
     * @return The width of the rectangle.
     */
    [[nodiscard]] double width() const { return y_max - y_min; };

    /**
     * Get the center of the rectangle.
     *
     * @return The geometric center of the rectangle.
     */
    [[nodiscard]] Vertex center() const { return {(x_max + x_min) / 2, (y_max + y_min) / 2}; };

    /**
     * Get the diagonal of the rectangle.
     *
     * @return The diagonal of the rectangle.
     */
    [[nodiscard]] double diagonal() const;

    /**
     * Get the squared diagonal of the rectangle.
     *
     * @return The squared diagonal of the rectangle.
     */
    [[nodiscard]] double diagonal_squared() const;

    /**
     * Get the area of the rectangle.
     *
     * @return The area of the rectangle.
     */
    [[nodiscard]] double area() const { return length() * width(); }

    [[nodiscard]] bool is_empty() const { return x_min > x_max || y_min > y_max; }

    /**
     * Check whether the rectangle intersects with another rectangle.
     *
     * @param other The other rectangle.
     * @return True iff the rectangles intersect.
     */
    [[nodiscard]] bool intersects(const Rectangle &other) const {
        return x_max >= other.x_min && x_min <= other.x_max && y_max >= other.y_min && y_min <= other.y_max;
    }

    /**
     * Check whether the interior of the rectangle intersects with another rectangle.
     *
     * @param other The other rectangle.
     * @return True iff the interiors intersect.
     */
    [[nodiscard]] bool interior_intersects(const Rectangle &other) const {
        return x_max > other.x_min && x_min < other.x_max && y_max > other.y_min && y_min < other.y_max;
    }

    /**
     * Check whether the rectangle intersects with a shape from the environment model.
     *
     * @param shape A shape from the environment model.
     * @return True iff the rectangle intersects with the shape.
     */
    [[nodiscard]] bool intersects(const std::shared_ptr<Shape> &shape) const;

    [[nodiscard]] Rectangle intersect_with(const Rectangle &other) const {
        if (!intersects(other)) {
            return {.x_min = x_min, .y_min = y_min, .x_max = x_min - 1, .y_max = y_min - 1}; // an empty rectangle
        }
        return {.x_min = std::max(x_min, other.x_min),
                .y_min = std::max(y_min, other.y_min),
                .x_max = std::min(x_max, other.x_max),
                .y_max = std::min(y_max, other.y_max)};
    }

    // bounding box of the union of this and another rectangle
    void union_with_in_place(const Rectangle &other) {
        if (x_min == x_max || y_min == y_max) {
            x_min = other.x_min;
            y_min = other.y_min;
            x_max = other.x_max;
            y_max = other.y_max;
        } else {
            x_min = std::min(x_min, other.x_min);
            y_min = std::min(y_min, other.y_min);
            x_max = std::max(x_max, other.x_max);
            y_max = std::max(y_max, other.y_max);
        }
    }

    // bounding box of the union of this rectangle and a point
    void union_with_point_in_place(const Eigen::Vector2d &point) {
        x_min = std::min(x_min, point.x());
        y_min = std::min(y_min, point.y());
        x_max = std::max(x_max, point.x());
        y_max = std::max(y_max, point.y());
    }

    [[nodiscard]] bool contains(const Eigen::Vector2d &point) const {
        return x_min <= point.x() && x_max >= point.x() && y_min <= point.y() && y_max >= point.y();
    }

    [[nodiscard]] bool contains_strict(const Eigen::Vector2d &point) const {
        return x_min < point.x() && x_max > point.x() && y_min < point.y() && y_max > point.y();
    }

    bool operator==(const Rectangle &other) const {
        return x_min == other.x_min && y_min == other.y_min && x_max == other.x_max && y_max == other.y_max;
    }

    /**
     * Compute which rectangles from a given set are connected.
     *
     * @param rectangles A vector of rectangles.
     * @return A vector of connected components, where each component is a set of indices of the rectangles.
     */
    static std::vector<std::unordered_set<size_t>> connected_components(const std::vector<Rectangle> &rectangles);
};

inline std::ostream &operator<<(std::ostream &os, const Rectangle &rectangle) {
    os << "Rectangle{" << rectangle.x_min << ", " << rectangle.y_min << ", " << rectangle.x_max << ", "
       << rectangle.y_max << "}";
    return os;
}
} // namespace reach_flow::sets

BOOST_GEOMETRY_REGISTER_BOX_2D_4VALUES(reach_flow::sets::Rectangle, reach_flow::sets::Vertex, x_min, y_min, x_max,
                                       y_max)
