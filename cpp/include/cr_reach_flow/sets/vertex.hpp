#pragma once

#include <tuple>

namespace reach_flow::sets {
/// Struct representing a vertex.
struct Vertex {
    double x{};
    double y{};

    Vertex() = default;

    explicit Vertex(std::tuple<double, double> const &tuple) : x(std::get<0>(tuple)), y(std::get<1>(tuple)){};

    Vertex(double x, double y) : x(x), y(y){};

    inline Vertex operator-(Vertex const &other) const { return Vertex{x - other.x, y - other.y}; }

    inline Vertex operator+(Vertex const &other) const { return Vertex{x + other.x, y + other.y}; }

    inline bool operator==(Vertex const &other) const { return x == other.x && y == other.y; }

    /// Compares the angles of two vertices.
    static bool compare_angle(Vertex const &vertex1, Vertex const &vertex2);
};
} // namespace reach_flow::sets
