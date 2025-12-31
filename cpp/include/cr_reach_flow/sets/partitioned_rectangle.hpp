#pragma once

#include <boost/geometry.hpp>
#include <optional>
#include <set>
#include <variant>
#include <vector>

#include "cr_reach_flow/sets/rectangle.hpp"

namespace reach_flow::sets {
class PartitionedRectangle {
  public:
    PartitionedRectangle(const Rectangle &rectangle, const geometry::EigenPolyline &polyline);
    std::vector<Rectangle> get_AABBs_of_regions_on_right_side_of_polyline() const;
    std::vector<Rectangle> get_AABBs_of_regions_on_left_side_of_polyline() const;
    std::vector<Rectangle> get_AABBs_of_regions_on_same_side_of_polyline_as_point(const Eigen::Vector2d &point) const;
    std::vector<Rectangle>
    get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(const Eigen::Vector2d &point) const;

  private:
    const Rectangle &rectangle;
    const geometry::EigenPolyline &polyline;

    std::vector<std::vector<Eigen::Vector2d>> regions;
    std::vector<bool> regions_on_right_side_of_polyline;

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
    std::vector<std::vector<vertex_type_alias>>
    collect_vertices_on_border_for_each_region(const std::vector<vertex_type_alias> &border_vertices,
                                               const std::vector<std::optional<size_t>> &next,
                                               const std::vector<std::pair<size_t, size_t>> &interior_polylines) const;

    /**
     * test whether a region is on the right side of the polyline, i.e., given any point p in the region,
     * the cycle p->polyline[0]->polyline[1]->...->polyline[polyline.size() - 1] runs clock-wisely
     * Assumption: if found_interior_polyline_on_border is true, both indices in interior_polyline_on_border are
     * contained in vertices_on_border.
     */
    bool is_region_on_right_side_of_polyline(const std::vector<vertex_type_alias> &vertices_on_border,
                                             bool found_interior_polyline_on_border,
                                             std::pair<size_t, size_t> interior_polyline_on_border) const;

    /**
     * test whether a point p is on the right side of the polyline, i.e.,
     * the cycle p->polyline[0]->polyline[1]->...->polyline[polyline.size() - 1] runs clock-wisely
     */
    bool is_point_on_right_side_of_polyline(Eigen::Vector2d p) const;

    /**
     * Build a region by collecting all its vertices (including those inside the rectangle), append it to `regions`,
     * and record whether it lies on the right side of the polyline in `regions_on_right_side_of_polyline`.
     *
     * This function is used only during object construction.
     */
    void add_region_and_region_side_flag(const std::vector<std::pair<size_t, size_t>> &interior_polylines,
                                         const std::vector<vertex_type_alias> &vertices_on_border);

    /**
     * AABB for a region is computed from all vertices belonging to the region,
     * and then clamped to inside the rectangle.
     */
    Rectangle compute_AABB_for_region(const std::vector<Eigen::Vector2d> &region) const;
};
} // namespace reach_flow::sets
