#pragma once

#include <ostream>
#include <tuple>

namespace reach_flow::sets {
/**
 * Representation of a vertex in the 2D-plane.
 */
struct Vertex {
    double x{};
    double y{};

    Vertex() = default;

    explicit Vertex(std::tuple<double, double> const &tuple) : x(std::get<0>(tuple)), y(std::get<1>(tuple)){};

    Vertex(double x, double y) : x(x), y(y){};

    /**
     * Coordinate-wise subtraction of two vertices.
     *
     * @param other Minuend
     * @return Difference of the two vertices.
     */
    Vertex operator-(Vertex const &other) const { return Vertex{x - other.x, y - other.y}; }

    /**
     * Coordinate-wise addition of two vertices.
     *
     * @param other Summand
     * @return Sum of the two vertices.
     */
    Vertex operator+(Vertex const &other) const { return Vertex{x + other.x, y + other.y}; }

    /**
     * Coordinate-wise comparison of two vertices.
     *
     * @param other Other vertex
     * @return True iff both vertices have the same coordinates.
     */
    bool operator==(Vertex const &other) const { return x == other.x && y == other.y; }

    /**
     * Compare the counter-clockwise polar angle of two vertices with respect to the positive x-axis.
     *
     * @param vertex1 First vertex
     * @param vertex2 Second vertex
     * @return True iff the polar angle of vertex1 is larger than the polar angle of vertex2
     */
    static bool compare_angle(Vertex const &vertex1, Vertex const &vertex2);
};

inline std::ostream &operator<<(std::ostream &os, const Vertex &vertex) {
    os << "Vertex(" << vertex.x << ", " << vertex.y << ")";
    return os;
}
} // namespace reach_flow::sets
