#pragma once

#include "cr_reach_flow/sets/line.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/register/box.hpp>
#include <commonroad_cpp/geometry/shape.h>

#include <algorithm>
#include <memory>
#include <optional>
#include <ostream>
#include <set>
#include <unordered_set>
#include <variant>
#include <vector>

namespace bg = boost::geometry;

namespace reach_flow::sets {
class Rectangle {
  public: // TODO: some of these can be made private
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

    [[nodiscard]] bool contains(const Eigen::Vector2d &point) const {
        return x_min <= point.x() && x_max >= point.x() && y_min <= point.y() && y_max >= point.y();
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

    /**
     * Computes an overapproximation of the parts of a polyline that lay within the rectangle
     * @param polyline The given polyline, assumed to start and end outside the rectangle
     * @param out_interior_polylines Output parameter. Filled in with pairs, where each pair (i, j) with i <= j
     * is the indices of the beginning and the ending point of a part within the rectangle.
     * The beginning point of a part is the point with the greatest index that lays outside the rectangle before the
     * part, and the ending point of a part is the point with the least index that lays outside the rectangle after the
     * part.
     * @param out_intersection_points_on_top_edge Output parameter. Filled in with indices of the approximation of
     * each intersection points on the top edge, i.e., the edge with maximum value for y.
     * @param out_intersection_points_on_right_edge Output parameter. Filled in with indices of the approximation of
     * each intersection points on the right edge, i.e., the edge with maximum value for x.
     * @param out_intersection_points_on_bottom_edge Output parameter. Filled in with indices of the approximation of
     * each intersection points on the bottom edge, i.e., the edge with minimum value for y.
     * @param out_intersection_points_on_left_edge Output parameter. Filled in with indices of the approximation of
     * each intersection points on the left edge, i.e., the edge with minimum value for x.
     * @par example
     * For a rectangle with x_min = y_min = 0 and y_max = y_max = 5, and the following polyline:
     * @verbatim
     *  index                0        1       2       3       4        5       6       7
     *  points               (-1, 3)  (0, 2)  (1, 1)  (2, 0)  (3, -1)  (4, 0)  (5, 1)  (6, 2)
     *  point in rectangle?  False    True    True    True    False    True    True    False
     *  edge crossed         left                             bottom                   right
     *
     * the result of out_interior_polylines is [(0, 4), (4, 7)]
     * the result of out_intersection_points_on_top_edge and is []
     * the result of out_intersection_points_on_right_edge is [7]
     * the result of out_intersection_points_on_bottom_edge is [4]
     * the result of out_intersection_points_on_left_edge is [0]
     * @endverbatim
     */
    void intersect_with_polyline(const geometry::EigenPolyline &polyline,
                                 std::vector<std::pair<size_t, size_t>> &out_interior_polylines,
                                 std::vector<size_t> &out_intersection_points_on_top_edge,
                                 std::vector<size_t> &out_intersection_points_on_right_edge,
                                 std::vector<size_t> &out_intersection_points_on_bottom_edge,
                                 std::vector<size_t> &out_intersection_points_on_left_edge) const;

    /**
     * Split the rectangle into multiple axis-aligned rectangles with a non-self-intersecting polyline.
     * @param polyline The given non-self-intersecting polyline, assumed to start and end outside the rectangle.
     * @return A list of axis aligned rectangles whose union equals the original rectangle,
     * each being a bounding box of a region partitioned by the polyline.
     */
    std::vector<Rectangle> split_with_polyline(const geometry::EigenPolyline &polyline) const;

  private:
    enum Corner { TopLeft, TopRight, BottomRight, BottomLeft };
    class Splitter {
      public:
        Splitter(const Rectangle &rectangle, const geometry::EigenPolyline &polyline)
            : rectangle(rectangle), polyline(polyline){};
        std::vector<Rectangle> split() const;

      private:
        const Rectangle &rectangle;
        const geometry::EigenPolyline &polyline;

        /**
         * This type alias is used for representing the vertices of the different parts of the rectangle
         * divided by the polyline. It is an internal, temporary construct.
         * A vertex of a part may be either a corner of the rectangle, or one of the intersection points
         * between the polyline and the rectangle (which are approximated using the point in the polyline
         * with the corresponding index).
         */
        using vertex_type_alias = std::variant<Corner, size_t>;
        struct VertexLess {
            bool operator()(const vertex_type_alias &p1, const vertex_type_alias &p2) const {
                if (p1.index() != p2.index()) {
                    return p1.index() < p2.index();
                }
                if (std::holds_alternative<Corner>(p1)) {
                    return std::get<Corner>(p1) < std::get<Corner>(p2);
                }
                return std::get<size_t>(p1) < std::get<size_t>(p2);
            }
        };
        using VertexSet = std::set<vertex_type_alias, VertexLess>;

        // sorting the intersection points, making sure they are ordered in clockwise direction
        void sort_intersection_point_lists(std::vector<size_t> &intersection_points_on_top_edge,
                                           std::vector<size_t> &intersection_points_on_right_edge,
                                           std::vector<size_t> &intersection_points_on_bottom_edge,
                                           std::vector<size_t> &intersection_points_on_left_edge) const;

        /**
         * Returns a list of all vertices on the border, sorted in clock-wise direction.
         * Additionally, intersection points are repeated once, making the list ready to be split.
         * Input vectors are assumed to be sorted in clockwise direction -- should be called after
         * sort_intersection_point_lists
         */
        std::vector<vertex_type_alias>
        build_border_vertex_list(const std::vector<size_t> &intersection_points_on_top_edge,
                                 const std::vector<size_t> &intersection_points_on_right_edge,
                                 const std::vector<size_t> &intersection_points_on_bottom_edge,
                                 const std::vector<size_t> &intersection_points_on_left_edge) const;

        /**
         * @returns "next" vector for "vertices_on_border", split by "interior_polylines"
         * next[i] indicates the index of the next vertex of vertices_on_border[i] in the corresponding region,
         * null if it is the last vertex in that region
         */
        std::vector<std::optional<size_t>>
        compute_next_links(const std::vector<vertex_type_alias> &vertices_on_border,
                           const std::vector<std::pair<size_t, size_t>> &interior_polylines) const;

        /**
         * Collect vertices in each region from vertices_on_border, according to the corresponding next vector
         * Note: each set in the result contains only vertices of each region that is on the border of the rectangle,
         * and vertices are in the temporary representation, but not their coordinates.
         */
        std::vector<VertexSet> collect_vertices_on_border_for_each_region(
            const std::vector<vertex_type_alias> &border_vertices, const std::vector<std::optional<size_t>> &next,
            const std::vector<std::pair<size_t, size_t>> &interior_polylines) const;

        /**
         * Get coordinates of all vertices of a region, including those lying inside the rectangle.
         * Note: although regions are polygons, the vector does not represent a polygon as it is unsorted.
         */
        std::vector<Eigen::Vector2d>
        get_all_vertices_of_region(const std::vector<std::pair<size_t, size_t>> &interior_polylines,
                                   const VertexSet &vertices_on_border) const;

        /**
         * AABB for a region is computed from all vertices belonging to the region,
         * and then clamped to inside of the rectangle.
         */
        Rectangle compute_AABB_for_region(const std::vector<Eigen::Vector2d> &region) const;
    };
};

inline std::ostream &operator<<(std::ostream &os, const Rectangle &rectangle) {
    os << "Rectangle{" << rectangle.x_min << ", " << rectangle.y_min << ", " << rectangle.x_max << ", "
       << rectangle.y_max << "}";
    return os;
}
} // namespace reach_flow::sets

BOOST_GEOMETRY_REGISTER_BOX_2D_4VALUES(reach_flow::sets::Rectangle, reach_flow::sets::Vertex, x_min, y_min, x_max,
                                       y_max)
