#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <commonroad_cpp/geometry/types.h>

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
    enum class SortingState : uint8_t { unsorted, left_to_right, ccw, ccw_bottom_left_first };
    SortingState sorting_state;

    std::vector<Vertex> vec_vertices;

    // axis-aligned box enclosing the polygon
    Rectangle box{.x_min = std::numeric_limits<double>::infinity(),
                  .y_min = std::numeric_limits<double>::infinity(),
                  .x_max = -std::numeric_limits<double>::infinity(),
                  .y_max = -std::numeric_limits<double>::infinity()};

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
    void update_bounding_box(Vertex const &vertex) {
        box = {.x_min = std::min(x_min(), vertex.x),
               .y_min = std::min(y_min(), vertex.y),
               .x_max = std::max(x_max(), vertex.x),
               .y_max = std::max(y_max(), vertex.y)};
    };

    void compute_bounding_box();

  public:
    // Constructors

    Polygon();

    explicit Polygon(std::vector<Vertex> vec_vertices);

    explicit Polygon(std::tuple<double, double, double, double> const &rectangle);

    Polygon(double x_min, double y_min, double x_max, double y_max);

    static Polygon from_boost_polygon(const polygon_type &boost_polygon);

    /**
     * Compute the convex union (union then convex hull) of the given polygons.
     *
     * @param polygons The polygons to unify.
     * @return The polygon representing the convex union of the given polygons.
     */
    static Polygon convex_union(std::vector<Polygon> polygons);

    // Getters

    [[nodiscard]] Rectangle bounding_box() const { return this->box; }

    [[nodiscard]] double x_min() const { return this->box.x_min; }

    [[nodiscard]] double y_min() const { return this->box.y_min; }

    [[nodiscard]] double x_max() const { return this->box.x_max; }

    [[nodiscard]] double y_max() const { return this->box.y_max; }

    [[nodiscard]] bool empty() const { return vec_vertices.empty(); }

    [[nodiscard]] const std::vector<Vertex> &vertices() const { return vec_vertices; }

    // High-level operations

    /**
     * Check whether this polygon is approximately equal to another polygon.
     *
     * Will sort the vertices of both polygons before comparing them.
     *
     * @param other The other polygon.
     * @param epsilon The maximum distance between corresponding vertices.
     * @return True iff the polygons are approximately equal.
     */
    bool approx_equal(Polygon &other, double epsilon = 1e-6);

    /**
     * Convexify the polygon.
     *
     * @note using Andrew monotone chain, see
     * <a href="https://en.wikibooks.org/wiki/Algorithm_Implementation/Geometry/Convex_hull/Monotone_chain">Wikipedia
     * </a>
     */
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

    /**
     * Check whether the polygon contains the given point.
     *
     * @param x The x-coordinate of the point.
     * @param y The y-coordinate of the point.
     * @return True iff the polygon contains the point.
     */
    [[nodiscard]] bool contains_point(double x, double y) const;
};
} // namespace reach_flow::sets
