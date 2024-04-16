#pragma once

#include "cr_reach_flow/sets/vertex.hpp"

#include <cassert>
#include <limits>
#include <memory>
#include <tuple>
#include <vector>

namespace reach_flow::sets {
/// Polygon class that constitutes reachset nodes and position rectangles.
/// When used to represent a reachset node, it is defined in the position-velocity domain, and can be used to represent
/// a polygon in either the longitudinal or the lateral direction; When used to represent a position, it is defined in
/// the longitudinal/lateral position domain.
class Polygon {
  private:
    // ccw = counterclockwise
    enum SortingState { unsorted, left_to_right, ccw, ccw_bottom_left_first };
    SortingState sorting_state;

    std::vector<Vertex> vec_vertices;

    // axis-aligned box enclosing the polygon
    std::tuple<double, double, double, double> box{
        std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};

    // Vertex operations

    [[nodiscard]] Vertex const &get_vertex_with_cyclic_index(size_t i) const;

    void add_vertex(Vertex vertex);

    void sort_vertices_left_to_right();

    /**
     * Sort the vertices counterclockwise, starting with the bottom-left vertex.
     *
     * This is a preparation step for the Minkowski sum.
     */
    void sort_vertices_bottom_left_first();

    /// Removes an element if it is equal to its predecessor is equal. The first element is compared with the last
    /// element. The meaning of the operation depends on how the vertex array is sorted.
    void remove_duplicated_vertices();

    // Bounding box operations

    /// Updates the bounding box of the polygon to consider a new vertex.
    inline void update_bounding_box(Vertex const &vertex) {
        box = {std::min(x_min(), vertex.x), std::min(y_min(), vertex.y), std::max(x_max(), vertex.x),
               std::max(y_max(), vertex.y)};
    };

    void compute_bounding_box();

  public:
    // Constructors

    Polygon();

    explicit Polygon(std::vector<Vertex> const &vec_vertices);

    explicit Polygon(std::vector<Vertex> &&vec_vertices);

    explicit Polygon(std::tuple<double, double, double, double> const &rectangle);

    Polygon(double x_min, double y_min, double x_max, double y_max);

    // Getters

    [[nodiscard]] inline std::tuple<double, double, double, double> bounding_box() const { return this->box; }

    [[nodiscard]] inline double x_min() const { return std::get<0>(this->box); }

    [[nodiscard]] inline double y_min() const { return std::get<1>(this->box); }

    [[nodiscard]] inline double x_max() const { return std::get<2>(this->box); }

    [[nodiscard]] inline double y_max() const { return std::get<3>(this->box); }

    [[nodiscard]] inline bool empty() const { return vec_vertices.empty(); }

    [[nodiscard]] inline std::vector<Vertex> const &vertices() const { return vec_vertices; }

    // High-level operations

    /// Convexify the polygon.
    /// @note using Andrew monotone chain, see <a
    /// href="https://en.wikibooks.org/wiki/Algorithm_Implementation/Geometry/Convex_hull/Monotone_chain">
    void convexify();

    /// Intersects with the halfspace specified in the form of ax + by <= c.
    void intersect_halfspace(double a, double b, double c);

    /**
     * Compute the Minkowski sum with the given polygon in-place.
     *
     * @param polygon_other second summand (must be sorted counterclockwise with the bottom-left vertex first)
     */
    void minkowski_sum(Polygon &polygon_other);

    /// Linear mapping in two dimensional plane.
    /// Computes the zero-input response of the system.
    /// @note see <a
    /// href="https://ieeexplore.ieee.org/abstract/document/8047450?casa_token=kfXwS_YEKoEAAAAA:k6TBp5W4m1BDxAZuMWI8S8T1I-fe38s3txJkzuNjiUMPv2T9Ccp1rzCmzNx8Z27VnnIgA4LU-Q">
    /// *Computing the Drivable Area of Autonomous Road Vehicles in Dynamic Road Scenes*</a> , Sec.IV.A.
    void linear_mapping(double a11, double a12, double a21, double a22);

    /// Examines axis-aligned intersection
    [[nodiscard]] bool bb_intersects(const Polygon &other) const;
};
} // namespace reach_flow::sets
