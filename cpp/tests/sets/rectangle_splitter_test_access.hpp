#pragma once
#include "cr_reach_flow/sets/rectangle_splitter.hpp"

namespace reach_flow::sets::rectangle_splitter {
struct RectangleSplitterTestAccess {
    RectangleSplitter rectangle_splitter;
    using IntersectionPoint = RectangleSplitter::IntersectionPoint;

    auto &get_intersection_points_on_top_edge() { return rectangle_splitter.intersection_points_on_top_edge; }

    auto &get_intersection_points_on_right_edge() { return rectangle_splitter.intersection_points_on_right_edge; }

    auto &get_intersection_points_on_bottom_edge() { return rectangle_splitter.intersection_points_on_bottom_edge; }

    auto &get_intersection_points_on_left_edge() { return rectangle_splitter.intersection_points_on_left_edge; }

    auto &get_interior_polylines() { return rectangle_splitter.interior_polylines; }

    void rectangle_intersect_with_polyline(const geometry::EigenPolyline &polyline,
                                           std::vector<std::pair<size_t, size_t>> &out_interior_polyline_ranges) {
        rectangle_splitter.rectangle_intersect_with_polyline(polyline, out_interior_polyline_ranges);
    }

    auto get_coordinates_of_vertex(IntersectionPoint vertex) const {
        return rectangle_splitter.get_coordinates_of_vertex(vertex);
    }

    static auto compute_AABB_for_polyline(const std::span<const Eigen::Vector2d> &polyline) {
        return RectangleSplitter::compute_AABB_for_polyline(polyline);
    }
};
} // namespace reach_flow::sets::rectangle_splitter
