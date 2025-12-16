#pragma once

#include <boost/geometry.hpp>
#include <optional>
#include <set>
#include <variant>
#include <vector>

#include "cr_reach_flow/sets/rectangle.hpp"

namespace reach_flow::sets {
class RectangleSplitter {
  public:
    RectangleSplitter(const Rectangle &rectangle, const geometry::EigenPolyline &polyline)
        : rectangle(rectangle), polyline(polyline){};
    std::vector<Rectangle> split() const;

  private:
    const Rectangle &rectangle;
    const geometry::EigenPolyline &polyline;

    enum Corner { TopLeft, TopRight, BottomRight, BottomLeft };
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
    std::vector<VertexSet>
    collect_vertices_on_border_for_each_region(const std::vector<vertex_type_alias> &border_vertices,
                                               const std::vector<std::optional<size_t>> &next,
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
     * and then clamped to inside the rectangle.
     */
    Rectangle compute_AABB_for_region(const std::vector<Eigen::Vector2d> &region) const;
};
} // namespace reach_flow::sets
