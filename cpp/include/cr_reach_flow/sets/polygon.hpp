#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <boost/geometry/geometries/polygon.hpp>

#include <limits>
#include <tuple>
#include <vector>

namespace reach_flow::sets {

/**
 *  Polygon class that constitutes reachset nodes and position rectangles.
 *  When used to represent a reachset node, it is defined in the position-velocity domain, and can be used to represent
 *  a polygon in either the longitudinal or the lateral direction; When used to represent a position, it is defined in
 *  the longitudinal/lateral position domain.
 */
class ReachPolygon {
  private:
    // Boost.Geometry polygon using Vertex as point type, counter-clockwise orientation, and not closed
    // (i.e., first vertex is not repeated at the end)
    using BoostPolygon = boost::geometry::model::polygon<Vertex, false, false>;

    // Backing boost polygon
    BoostPolygon boost_polygon;

    // axis-aligned box enclosing the polygon
    Rectangle box{.x_min = std::numeric_limits<double>::infinity(),
                  .y_min = std::numeric_limits<double>::infinity(),
                  .x_max = -std::numeric_limits<double>::infinity(),
                  .y_max = -std::numeric_limits<double>::infinity()};

    explicit ReachPolygon(BoostPolygon boost_polygon);

    // Vertex operations

    /**
     * Get a vertex by its cyclic index.
     *
     * @param idx Index of the vertex to get.
     * @return The vertex at the given index mod number of vertices.
     */
    [[nodiscard]] const Vertex &get_vertex_mod(int idx) const;

    /**
     * Get the index of the bottom left vertex.
     *
     * @return Index of the bottom left vertex.
     */
    [[nodiscard]] size_t vertex_idx_bottom_left() const;

    // Bounding box operations

    /**
     * Compute the bounding box of the polygon.
     */
    void compute_bounding_box();

  public:
    // Constructors

    ReachPolygon() = default;

    explicit ReachPolygon(std::vector<Vertex> vertices);

    explicit ReachPolygon(std::tuple<double, double, double, double> const &rectangle);

    ReachPolygon(double x_min, double y_min, double x_max, double y_max);

    /**
     * Compute the convex union (union then convex hull) of the given polygons.
     *
     * @param polygons The polygons to unify.
     * @return The polygon representing the convex union of the given polygons.
     */
    static ReachPolygon convex_union(std::vector<ReachPolygon> polygons);

    // Getters

    [[nodiscard]] Rectangle bounding_box() const { return this->box; }

    [[nodiscard]] double x_min() const { return this->box.x_min; }

    [[nodiscard]] double y_min() const { return this->box.y_min; }

    [[nodiscard]] double x_max() const { return this->box.x_max; }

    [[nodiscard]] double y_max() const { return this->box.y_max; }

    [[nodiscard]] bool empty() const;

    [[nodiscard]] const std::vector<Vertex> &vertices() const;

    // High-level operations

    /**
     * Check whether this polygon is approximately equal to another polygon.
     *
     * @param other The other polygon.
     * @param epsilon The maximum distance between corresponding vertices.
     * @return True iff the polygons are approximately equal.
     */
    bool approx_equal(const ReachPolygon &other, double epsilon = 1e-6) const;

    /**
     * Convexify the polygon.
     *
     * @note using Andrew monotone chain, see
     * <a href="https://en.wikibooks.org/wiki/Algorithm_Implementation/Geometry/Convex_hull/Monotone_chain">Wikipedia
     * </a>
     */
    void convexify();

    /**
     * Intersects with the halfspace specified in the form of ax + by <= c.
     *
     * @param a Coefficient of x in the halfspace equation.
     * @param b Coefficient of y in the halfspace equation.
     * @param c Constant term in the halfspace equation.
     */
    void intersect_halfspace(double a, double b, double c);

    /**
     * Compute the Minkowski sum with the given polygon in-place.
     *
     * @param other second summand
     */
    void minkowski_sum(const ReachPolygon &other);

    /**
     * Linear mapping in two-dimensional plane.
     * Computes the zero-input response of the system.
     * @note see <a
     * href="https://ieeexplore.ieee.org/abstract/document/8047450?casa_token=kfXwS_YEKoEAAAAA:k6TBp5W4m1BDxAZuMWI8S8T1I-fe38s3txJkzuNjiUMPv2T9Ccp1rzCmzNx8Z27VnnIgA4LU-Q">
     * *Computing the Drivable Area of Autonomous Road Vehicles in Dynamic Road Scenes*</a> , Sec.IV.A.
     */
    void linear_mapping(double a11, double a12, double a21, double a22);

    /**
     * Checks whether the bounding boxes of two polygons intersect.
     *
     * @param other The other polygon.
     * @return True iff the bounding boxes of the two polygons intersect.
     */
    [[nodiscard]] bool bb_intersects(const ReachPolygon &other) const;

    /**
     * Check whether the polygon intersects with another polygon.
     *
     * @param other The other polygon.
     * @return True iff the polygons intersect.
     */
    [[nodiscard]] bool intersects(const ReachPolygon &other) const;

    /**
     * Check whether the interiors of the polygon intersects with the interior of another polygon.
     *
     * In contrast to intersects, this method returns false if the polygons only share a boundary.
     * In other words, the area of the intersection must be greater than zero.
     *
     * @param other The other polygon.
     * @return True iff the interiors of the polygons intersect.
     */
    [[nodiscard]] bool interior_intersects(const ReachPolygon &other) const;

    /**
     * Check whether the polygon fully contains the given polygon.
     *
     * @param other The other polygon.
     * @return True iff the polygon contains the other polygon.
     */
    [[nodiscard]] bool contains(const ReachPolygon &other) const;

    /**
     * Check whether the polygon contains the given point.
     *
     * @param point The point.
     * @return True iff the polygon contains the point.
     */
    [[nodiscard]] bool contains(const Vertex &point) const;
};
} // namespace reach_flow::sets
