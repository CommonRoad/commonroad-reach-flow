#pragma once

#include <boost/geometry.hpp>
#include <optional>
#include <set>
#include <span>
#include <variant>
#include <vector>

#include "cr_reach_flow/sets/rectangle.hpp"

#include <gtest/gtest.h>

namespace reach_flow::sets::rectangle_splitter {

class RectangleSplitter {
  public:
    RectangleSplitter(const Rectangle &rectangle, const std::vector<geometry::EigenPolyline> &interior_polylines);
    RectangleSplitter(const Rectangle &rectangle, const geometry::EigenPolyline &polyline);
    std::vector<Rectangle>
    get_AABBs_of_regions_on_same_side_of_polyline_as_point(const geometry::EigenPolyline &polyline,
                                                           const Eigen::Vector2d &point) const;
    std::vector<Rectangle>
    get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(const geometry::EigenPolyline &polyline,
                                                               const Eigen::Vector2d &point) const;
    std::vector<Rectangle> get_AABBs_of_regions_on_right_side_of_polyline() const;
    std::vector<Rectangle> get_AABBs_of_regions_on_left_side_of_polyline() const;

  private:
    const Rectangle &rectangle;

    std::vector<std::span<const Eigen::Vector2d>> interior_polylines;
    std::vector<Rectangle> bboxes_of_interior_polylines;

    enum Corner { TopLeft, TopRight, BottomRight, BottomLeft };
    struct IntersectionPoint {
        size_t interior_polyline_idx;
        bool is_head_of_interior_polyline_else_tail;
        bool operator==(const IntersectionPoint &other) const {
            return interior_polyline_idx == other.interior_polyline_idx &&
                   is_head_of_interior_polyline_else_tail == other.is_head_of_interior_polyline_else_tail;
        }

        auto operator<=>(const IntersectionPoint &) const = default;
    };

    std::vector<IntersectionPoint> intersection_points_on_top_edge;
    std::vector<IntersectionPoint> intersection_points_on_right_edge;
    std::vector<IntersectionPoint> intersection_points_on_bottom_edge;
    std::vector<IntersectionPoint> intersection_points_on_left_edge;

    /**
     * This type alias is used for representing the vertices of the different parts of the rectangle
     * divided by the polyline. It is an internal, temporary construct.
     * A vertex of a part may be either a corner of the rectangle, or one of the intersection points
     * between the polyline and the rectangle. An intersection point is either the head or the tail of
     * an interior polyline, and is represented with a pair (i, b), where i is the index of the interior polyline
     * in `interior_polylines` it is on, and b is true if it is the head of `interior_polylines[i]`, false if tail.
     */
    using vertex_type_alias = std::variant<Corner, IntersectionPoint>;
    struct VertexLess {
        bool operator()(const vertex_type_alias &p1, const vertex_type_alias &p2) const {
            if (p1.index() != p2.index()) {
                return p1.index() < p2.index();
            }
            if (std::holds_alternative<Corner>(p1)) {
                return std::get<Corner>(p1) < std::get<Corner>(p2);
            }
            return std::get<IntersectionPoint>(p1) < std::get<IntersectionPoint>(p2);
        }
    };
    using VertexSet = std::set<vertex_type_alias, VertexLess>;
    Eigen::Vector2d get_coordinates_of_vertex(const vertex_type_alias &vertex) const;

    struct Region {
        std::set<Corner> corners;
        std::set<size_t> interior_polyline_indices;
        bool is_region_on_right_side_of_polyline;
    };

    /**
     * Computes an overapproximation of the parts of a polyline that lay within the rectangle, and store
     * the intersection points on each edge of the rectangle (approximated with the nearest point on the polyline
     * that lies on the border of the rectangle or outside the rectangle) in members `intersection_points_on_[XX]_edge`.
     * @param polyline The given polyline,
     * assumed to start and end outside the rectangle or on the border of the rectangle
     * @param out_interior_polyline_ranges Output parameter. Filled in with pairs, where each pair (i, j) with i <= j
     * is the indices of the beginning and the ending point of a part within the rectangle.
     * The beginning point of a part is the point with the greatest index that
     * lays outside the rectangle or on the borderbefore the part,
     * and the ending point of a part is the point with the least index that
     * lays outside the rectangle or on the border after the part.
     * @par example
     * For a rectangle with x_min = y_min = -1 and y_max = y_max = 6, and the following polyline:
     * @verbatim
     *  index                         0        1       2       3       4        5       6       7
     *  points                        (-1, 3)  (0, 2)  (1, 1)  (2, 0)  (3, -1)  (4, 0)  (5, 1)  (6, 2)
     *  point strictly in rectangle?  False    True    True    True    False    True    True    False
     *  edge crossed                  left                             bottom                   right
     *
     * the result of out_interior_polyline_ranges is [(0, 4), (4, 7)]
     * the result of intersection_points_on_top_edge and is []
     * the result of intersection_points_on_right_edge is [7]
     * the result of intersection_points_on_bottom_edge is [4]
     * the result of intersection_points_on_left_edge is [0]
     * @endverbatim
     */
    void rectangle_intersect_with_polyline(const geometry::EigenPolyline &polyline,
                                           std::vector<std::pair<size_t, size_t>> &out_interior_polyline_ranges);

    std::vector<Region> split_and_get_all_regions() const;

    Rectangle compute_AABB_for_polyline(const std::span<const Eigen::Vector2d> &polyline) const;

    void collect_intersection_points_on_each_edge_from_interior_polylines();

    // sorting the intersection points, making sure they are ordered in clockwise direction
    void sort_intersection_point_lists();

    /**
     * Returns a list of all vertices on the border, sorted in clock-wise direction.
     * Additionally, intersection points are repeated once, making the list ready to be split.
     * Input vectors are assumed to be sorted in clockwise direction
     */
    std::vector<vertex_type_alias> build_border_vertex_list() const;

    /**
     * @returns "next" vector for "vertices_on_border", split by "interior_polylines"
     * next[i] indicates the index of the next vertex of vertices_on_border[i] in the corresponding region,
     * null if it is the last vertex in that region
     */
    std::vector<std::optional<size_t>>
    compute_next_links(const std::vector<vertex_type_alias> &vertices_on_border) const;

    /**
     * Collect vertices in each region from vertices_on_border, according to the corresponding next vector
     * Note: each set in the result contains only vertices of each region that is on the border of the rectangle,
     * and vertices are in the temporary representation, but not their coordinates.
     */
    std::vector<std::vector<vertex_type_alias>>
    collect_vertices_on_border_for_each_region(const std::vector<vertex_type_alias> &border_vertices,
                                               const std::vector<std::optional<size_t>> &next) const;

    /**
     * test whether a region is on the right side of the polyline `interior_polylines[idx_interior_polyline_on_border]`,
     * i.e., given any point p in the region, the cycle p->polyline[0]->polyline[1]->...->polyline[polyline.size() - 1]
     * runs clock-wisely
     * Assumption: if found_interior_polyline_on_border is true, both the head and the tail of
     * `interior_polylines[idx_interior_polyline_on_border]` are contained in vertices_on_border.
     */
    bool is_region_on_right_side_of_polyline(const std::vector<vertex_type_alias> &vertices_of_region_on_border,
                                             size_t idx_interior_polyline_on_border) const;

    /**
     * Build a region by collecting all its vertices (including those inside the rectangle),
     * and computes whether it lies on the right side of the polyline.
     */
    Region compute_region(const std::vector<vertex_type_alias> &vertices_of_region_on_border) const;

    /**
     * AABB for a region is computed from all vertices belonging to the region,
     * and then clamped to inside the rectangle.
     */
    Rectangle compute_AABB_for_region(const Region &region) const;

    bool is_point_on_right_side_of_polyline(const geometry::EigenPolyline &polyline,
                                            const Eigen::Vector2d &point) const;

    FRIEND_TEST(RectangleSplitterTest, Intersect_OutputIndicesValidAndOutside);
    FRIEND_TEST(RectangleSplitterTest, Intersect_InteriorPolylineIndexOrder);
    FRIEND_TEST(RectangleSplitterTest, Intersect_IntersectionPointsOnTopEdgeOnTopEdgeAndTightApprox);
    FRIEND_TEST(RectangleSplitterTest, Intersect_IntersectionPointsOnRightEdgeOnRightEdgeAndTightApprox);
    FRIEND_TEST(RectangleSplitterTest, Intersect_IntersectionPointsOnBottomEdgeOnBottomEdgeAndTightApprox);
    FRIEND_TEST(RectangleSplitterTest, Intersect_IntersectionPointsOnLeftEdgeOnLeftEdgeAndTightApprox);
    FRIEND_TEST(RectangleSplitterTest, Intersect_ListsOfIntersectionPointsDisjointAndMatchInteriorPolylines);
    FRIEND_TEST(RectangleSplitterTest, Intersect_LengthInteriorPolyline);
    FRIEND_TEST(RectangleSplitterTest, Intersect_InteriorPolylinesNotOverlapping);
    FRIEND_TEST(RectangleSplitterTest, Split_Union_Eq_Orignal_Rectangle);
    FRIEND_TEST(RectangleSplitterTest, Split_RegionWithinRectangle);
};
} // namespace reach_flow::sets::rectangle_splitter
