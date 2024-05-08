#include "cr_reach_flow/sets/vertex.hpp"

using namespace reach_flow::sets;

bool Vertex::compare_angle(const Vertex &vertex1, const Vertex &vertex2) {
    if (vertex1 == Vertex{0, 0} || vertex2 == Vertex{0, 0}) {
        // We cannot compute the angle for the origin, so always return false
        return false;
    }

    // Compute cosines of the angle between the vertices and the x-axis
    double c1 = vertex1.x * vertex1.x / (vertex1.x * vertex1.x + vertex1.y * vertex1.y);
    double c2 = vertex2.x * vertex2.x / (vertex2.x * vertex2.x + vertex2.y * vertex2.y);

    // Adjust the cosine values based on the quadrant of the vertices
    // We want the following order of quadrants: (+, +) > (-, +) > (-, -) > (+, -)
    // Within each quadrant, we compare the vertices using the cosine values
    int sign1;
    int add1;
    if (vertex1.x < 0) {
        sign1 = 1;
    } else {
        sign1 = -1;
    }
    if (vertex1.y < 0) {
        add1 = 3;
        sign1 = sign1 * -1;
    } else {
        add1 = 1;
    }

    int sign2;
    int add2;
    if (vertex2.x < 0) {
        sign2 = 1;
    } else {
        sign2 = -1;
    }
    if (vertex2.y < 0) {
        add2 = 3;
        sign2 = sign2 * -1;
    } else {
        add2 = 1;
    }

    c1 = add1 + sign1 * c1;
    c2 = add2 + sign2 * c2;

    return c1 < c2;
}
