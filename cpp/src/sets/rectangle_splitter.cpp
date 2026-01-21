#include "cr_reach_flow/sets/rectangle_splitter.hpp"

#include <algorithm>
#include <spdlog/spdlog.h>

using namespace reach_flow::sets;
using namespace reach_flow::sets::rectangle_splitter;

RectangleSplitter::RectangleSplitter(const Rectangle &rectangle,
                                     const std::vector<geometry::EigenPolyline> &interior_polylines_data)
    : rectangle(rectangle) {
    interior_polylines.reserve(interior_polylines_data.size());
    for (const auto &interior_polyline : interior_polylines_data) {
        interior_polylines.emplace_back(interior_polyline);
    }
    if (interior_polylines.empty()) {
        spdlog::warn("No interior polyline: result will be empty");
        return;
    }

    bboxes_of_interior_polylines.reserve(interior_polylines.size());
    std::ranges::transform(
        interior_polylines, std::back_inserter(bboxes_of_interior_polylines),
        [this](const auto &interior_polyline) { return compute_AABB_for_polyline(interior_polyline); });

    collect_intersection_points_on_each_edge_from_interior_polylines();
    sort_intersection_point_lists();
}

RectangleSplitter::RectangleSplitter(const Rectangle &rectangle, const geometry::EigenPolyline &polyline)
    : rectangle(rectangle) {
    // step 1: get intersection points
    std::vector<std::pair<size_t, size_t>> interior_polyline_ranges;
    rectangle_intersect_with_polyline(polyline, interior_polyline_ranges);

    interior_polylines.reserve(interior_polyline_ranges.size());
    for (const auto &[start_idx, end_idx] : interior_polyline_ranges) {
        assert(start_idx <= end_idx);
        assert(end_idx <= polyline.size());
        interior_polylines.emplace_back(polyline.data() + start_idx, end_idx - start_idx + 1);
    }

    // note that this action depends on the value in `interior_polylines`,
    // and thus should only be performed after the initialization of `interior_polylines`
    sort_intersection_point_lists();

    bboxes_of_interior_polylines.reserve(interior_polylines.size());
    std::ranges::transform(
        interior_polylines, std::back_inserter(bboxes_of_interior_polylines),
        [this](const auto &interior_polyline) { return compute_AABB_for_polyline(interior_polyline); });
}

void RectangleSplitter::rectangle_intersect_with_polyline(
    const geometry::EigenPolyline &polyline, std::vector<std::pair<size_t, size_t>> &out_interior_polyline_ranges) {
    if (rectangle.contains_strict(polyline.front()) || rectangle.contains_strict(polyline.back())) {
        throw std::invalid_argument("Polyline must start and end outside the rectangle.");
    }

    bool inside = false;
    std::pair<size_t, size_t> part_index{0, 0};

    // the 0-th point is skipped -- it is assumed to be outside the rectangle or on the border
    for (size_t i = 1; i < polyline.size(); ++i) {
        bool point_inside = rectangle.contains_strict(polyline[i]);
        if (inside != point_inside) {
            /**
             * if an intersection point is shared by two segments, i.e.,
             * (a) the polyline touches the border of the rectangle from inside, or
             * (b) the polyline enters the rectangle slightly (only one sample point),
             * do not count this point as intersection point
             * considerations:
             * case (a):
             * 1. boost intersection behaves this way;
             * 2. the rectangle will still be split there, only the results will be more over-approximated
             * case (b):
             * we will lose a tiny region on one of the two sides of the polyline, but:
             * 1. its size is so little that it is neglectable
             * 2. it is very close to the unwanted side, so that in practice, it will not be a preferrable set
             */
            if (i < polyline.size() - 1 && inside == rectangle.contains_strict(polyline[i + 1])) {
                continue;
            }

            size_t p_out, p_in;
            bool is_head_of_interior_polyline_else_tail = !inside && point_inside;
            size_t cur_idx_interior_polyline = out_interior_polyline_ranges.size();
            if (is_head_of_interior_polyline_else_tail) { // polyline "enters" rectangle
                inside = true;
                part_index.first = i - 1;
                p_out = i - 1;
                p_in = i;
            } else { // polyline "leaves" rectangle
                inside = false;
                part_index.second = i;
                out_interior_polyline_ranges.emplace_back(part_index);
                p_out = i;
                p_in = i - 1;
            }

            /**
             * the approximation of the intersection point:
             * the nearest point on the polyline that lies outside the rectangle or on the border
             */
            IntersectionPoint vertex_out{cur_idx_interior_polyline, is_head_of_interior_polyline_else_tail};
            if (polyline[p_out].x() <= rectangle.x_min && polyline[p_in].x() > rectangle.x_min) {
                intersection_points_on_left_edge.emplace_back(vertex_out);
            } else if (polyline[p_out].x() >= rectangle.x_max && polyline[p_in].x() < rectangle.x_max) {
                intersection_points_on_right_edge.emplace_back(vertex_out);
            } else if (polyline[p_out].y() <= rectangle.y_min && polyline[p_in].y() > rectangle.y_min) {
                intersection_points_on_bottom_edge.emplace_back(vertex_out);
            } else if (polyline[p_out].y() >= rectangle.y_max && polyline[p_in].y() < rectangle.y_max) {
                intersection_points_on_top_edge.emplace_back(vertex_out);
            }
        }
    }
}

std::vector<RectangleSplitter::Region> RectangleSplitter::split_and_get_all_regions() const {
    std::vector<Region> regions;

    std::vector<vertex_type_alias> vertices_on_border = build_border_vertex_list();

    std::vector<std::optional<size_t>> next = compute_next_links(vertices_on_border);
    const std::vector<std::vector<vertex_type_alias>> regions_temp =
        collect_vertices_on_border_for_each_region(vertices_on_border, next);

    const size_t n_regions = regions_temp.size();
    regions.reserve(n_regions);
    std::ranges::transform(regions_temp, std::back_inserter(regions), [this](const auto &vertices_on_border_of_region) {
        return compute_region(vertices_on_border_of_region);
    });

    return regions;
}

Rectangle RectangleSplitter::compute_AABB_for_polyline(const std::span<const Eigen::Vector2d> &polyline) const {
    Rectangle bbox;

    auto min_x_it = std::ranges::min_element(polyline, [](auto const &p1, auto const &p2) { return p1.x() < p2.x(); });
    bbox.x_min = min_x_it->x();

    auto max_x_it = std::ranges::max_element(polyline, [](auto const &p1, auto const &p2) { return p1.x() < p2.x(); });
    bbox.x_max = max_x_it->x();

    auto min_y_it = std::ranges::min_element(polyline, [](auto const &p1, auto const &p2) { return p1.y() < p2.y(); });
    bbox.y_min = min_y_it->y();

    auto max_y_it = std::ranges::max_element(polyline, [](auto const &p1, auto const &p2) { return p1.y() < p2.y(); });
    bbox.y_max = max_y_it->y();

    return bbox;
}

Eigen::Vector2d RectangleSplitter::get_coordinates_of_vertex(const vertex_type_alias &vertex) const {
    if (vertex.index() == 0) {
        assert(std::get<Corner>(vertex) < 4);
        switch (std::get<Corner>(vertex)) {
        case TopLeft:
            return {rectangle.x_min, rectangle.y_max};
        case TopRight:
            return {rectangle.x_max, rectangle.y_max};
        case BottomRight:
            return {rectangle.x_max, rectangle.y_min};
        case BottomLeft:
            return {rectangle.x_min, rectangle.y_min};
        }
    } else {
        auto [idx_polyline, is_head_else_tail] = std::get<IntersectionPoint>(vertex);
        assert(interior_polylines.size() > idx_polyline);
        size_t idx = is_head_else_tail ? 0 : interior_polylines[idx_polyline].size() - 1;
        return interior_polylines[idx_polyline][idx];
    }
}

void RectangleSplitter::collect_intersection_points_on_each_edge_from_interior_polylines() {
    for (size_t i = 0; i < interior_polylines.size(); ++i) {
        const auto &interior_polyline = interior_polylines[i];
        if (interior_polyline.size() < 2) {
            continue;
        }

        for (bool is_head_else_tail : {true, false}) {
            auto intersection_point =
                is_head_else_tail ? interior_polyline[0] : interior_polyline[interior_polyline.size() - 1];
            IntersectionPoint intersection_vertex{i, is_head_else_tail};

            double d_left = std::abs(intersection_point.x() - rectangle.x_min);
            double d_right = std::abs(intersection_point.x() - rectangle.x_max);
            double d_bottom = std::abs(intersection_point.y() - rectangle.y_min);
            double d_top = std::abs(intersection_point.y() - rectangle.y_max);

            struct Candidate {
                double dist;
                std::vector<IntersectionPoint> *list;
            };

            std::array<Candidate, 4> c = {{{.dist = d_top, .list = &intersection_points_on_top_edge},
                                           {.dist = d_right, .list = &intersection_points_on_right_edge},
                                           {.dist = d_bottom, .list = &intersection_points_on_bottom_edge},
                                           {.dist = d_left, .list = &intersection_points_on_left_edge}}};

            auto *min_it = std::ranges::min_element(c, [](const auto &a, const auto &b) { return a.dist < b.dist; });

            min_it->list->emplace_back(intersection_vertex);
        }
    }
}

void RectangleSplitter::sort_intersection_point_lists() {
    // points on the top edge should be ordered from left to right, i.e., their x coords should be increasing
    std::ranges::sort(intersection_points_on_top_edge, [this](IntersectionPoint &v1, IntersectionPoint &v2) {
        auto p1 = get_coordinates_of_vertex(v1);
        auto p2 = get_coordinates_of_vertex(v2);
        return p1.x() < p2.x();
    });
    // points on the right edge should be ordered from top to bottom, i.e., their y coords should be decreasing
    std::ranges::sort(intersection_points_on_right_edge, [this](IntersectionPoint &v1, IntersectionPoint &v2) {
        auto p1 = get_coordinates_of_vertex(v1);
        auto p2 = get_coordinates_of_vertex(v2);
        return p1.y() > p2.y();
    });
    // points on the bottom edge should be ordered from right to left, i.e., their x coords should be decreasing
    std::ranges::sort(intersection_points_on_bottom_edge, [this](IntersectionPoint &v1, IntersectionPoint &v2) {
        auto p1 = get_coordinates_of_vertex(v1);
        auto p2 = get_coordinates_of_vertex(v2);
        return p1.x() > p2.x();
    });
    // points on the left edge should be ordered from bottom to top, i.e., their y coords should be increasing
    std::ranges::sort(intersection_points_on_left_edge, [this](IntersectionPoint &v1, IntersectionPoint &v2) {
        auto p1 = get_coordinates_of_vertex(v1);
        auto p2 = get_coordinates_of_vertex(v2);
        return p1.y() < p2.y();
    });
}

std::vector<RectangleSplitter::vertex_type_alias> RectangleSplitter::build_border_vertex_list() const {
    /**
     * Constructing a vector with all vertices (including the 4 corners of the rectangle and all intersection points)
     * Points are ordered in clockwise direction
     * It is then split into different sublists, each representing one region independently
     * Additionally, each intersection point has a duplicated one in the list,
     * because each of them is shared by two regions.
     */
    std::vector<vertex_type_alias> vertices_on_border;
    const auto n_points = intersection_points_on_top_edge.size() + intersection_points_on_right_edge.size() +
                          intersection_points_on_bottom_edge.size() + intersection_points_on_left_edge.size();
    vertices_on_border.reserve(4 + n_points * 2);
    vertices_on_border.emplace_back(Corner::TopLeft);
    for (auto vertex : intersection_points_on_top_edge) {
        vertices_on_border.emplace_back(vertex);
        vertices_on_border.emplace_back(vertex);
    }
    vertices_on_border.emplace_back(Corner::TopRight);
    for (auto vertex : intersection_points_on_right_edge) {
        vertices_on_border.emplace_back(vertex);
        vertices_on_border.emplace_back(vertex);
    }
    vertices_on_border.emplace_back(Corner::BottomRight);
    for (auto vertex : intersection_points_on_bottom_edge) {
        vertices_on_border.emplace_back(vertex);
        vertices_on_border.emplace_back(vertex);
    }
    vertices_on_border.emplace_back(Corner::BottomLeft);
    for (auto vertex : intersection_points_on_left_edge) {
        vertices_on_border.emplace_back(vertex);
        vertices_on_border.emplace_back(vertex);
    }

    return vertices_on_border;
}

std::vector<std::optional<size_t>>
RectangleSplitter::compute_next_links(const std::vector<vertex_type_alias> &vertices_on_border) const {
    /**
     * the vector next stores for each vertex on border the index (in vertices_on_border) of its next vertex on some
     * region example: (TL is short for TopLeft, TR TopRight, and so on) vertices_on_border = [TL, 3, 3, TR, 5, 5, BR,
     * BL] next1 = [1, 2, 3, 4, 5, 6, 7, None] next2 = [1, 5, 3, 4, None, 6, 7, None] with next1, vertices_on_border is
     * not yet split; with next2, it is split into two parts: TL-3-5-BR-BL and 3-TR-5
     */
    std::vector<std::optional<size_t>> next(vertices_on_border.size());
    for (size_t i = 0; i < vertices_on_border.size() - 1; ++i) {
        next[i] = i + 1;
    }
    next.back() = std::nullopt;

    // splitting the polygon with each interior_polyline
    for (size_t idx_polyline = 0; idx_polyline < interior_polylines.size(); ++idx_polyline) {
        auto head_it = std::ranges::find(vertices_on_border, vertex_type_alias{IntersectionPoint{idx_polyline, true}});
        auto tail_it = std::ranges::find(vertices_on_border, vertex_type_alias{IntersectionPoint{idx_polyline, false}});
        if (head_it != vertices_on_border.end() && tail_it != vertices_on_border.end()) {
            auto head_idx = static_cast<size_t>(std::distance(vertices_on_border.begin(), head_it));
            auto tail_idx = static_cast<size_t>(std::distance(vertices_on_border.begin(), tail_it));
            const size_t smaller_index = std::min(head_idx, tail_idx);
            const size_t larger_index = std::max(head_idx, tail_idx);
            next[smaller_index] = larger_index + 1;
            next[larger_index] = std::nullopt;
        }
    }

    return next;
}

std::vector<std::vector<RectangleSplitter::vertex_type_alias>>
RectangleSplitter::collect_vertices_on_border_for_each_region(const std::vector<vertex_type_alias> &vertices_on_border,
                                                              const std::vector<std::optional<size_t>> &next) const {
    // the polyline does not cross itself, thus, with each time it crosses the rectangle
    // (creating one interior polyline), one of the regions is split into two, adding one new region
    // thus the number of regions is interior_polylines.size() + 1
    const size_t n_regions = interior_polylines.size() + 1;

    // get the vertices in each region contained in vertex_on_border
    std::vector<std::vector<vertex_type_alias>> regions_temp_representation(n_regions);
    std::vector visited(vertices_on_border.size(), false);
    for (size_t i = 0; i < n_regions; ++i) {
        size_t index = 0;
        // find the start of a new region
        while (visited[index]) {
            ++index;
        }
        // iterate the vertices belonging to this region according to the vector next
        while (true) {
            regions_temp_representation[i].emplace_back(vertices_on_border[index]);
            visited[index] = true;
            if (!next[index].has_value())
                break;
            index = next[index].value();
        }
    }

    return regions_temp_representation;
}

RectangleSplitter::Region
RectangleSplitter::compute_region(const std::vector<vertex_type_alias> &vertices_of_region_on_border) const {
    VertexSet set_of_vertices_on_border(vertices_of_region_on_border.begin(), vertices_of_region_on_border.end());
    Region region;

    // first, add corners of the rectangle contained in the region
    if (set_of_vertices_on_border.contains(TopLeft)) {
        region.corners.emplace(TopLeft);
    }
    if (set_of_vertices_on_border.contains(TopRight)) {
        region.corners.emplace(TopRight);
    }
    if (set_of_vertices_on_border.contains(BottomRight)) {
        region.corners.emplace(BottomRight);
    }
    if (set_of_vertices_on_border.contains(BottomLeft)) {
        region.corners.emplace(BottomLeft);
    }

    size_t idx_interior_polyline_on_border = 0;
    bool found_interior_polyline_on_border = false;

    // secondly, for each interior polyline, if both of its start and end are in the region,
    // add the index of this polyline into this region
    for (size_t idx_polyline = 0; idx_polyline < interior_polylines.size(); ++idx_polyline) {
        vertex_type_alias head = vertex_type_alias{IntersectionPoint{idx_polyline, true}};
        vertex_type_alias tail = vertex_type_alias{IntersectionPoint{idx_polyline, false}};
        if (set_of_vertices_on_border.contains(head) && set_of_vertices_on_border.contains(tail)) {
            region.interior_polyline_indices.emplace(idx_polyline);
            // storing the first interior polyline found for checking the polyline's orientation in this region
            if (!found_interior_polyline_on_border) {
                found_interior_polyline_on_border = true;
                idx_interior_polyline_on_border = idx_polyline;
            }
        }
    }

    if (!found_interior_polyline_on_border || vertices_of_region_on_border.size() < 2) {
        /**
         * This could happen e.g. when two intersection point on the top/bottom edge have the same x coordinate
         * (or left/right, same y coordinate). In such case, `build_border_vertex_list` and `build_next_links`
         * can behave unexpectedly.
         * We do not handle this case because this is rare in practice (but I cannot prove that it's impossible),
         * and it's very tricky and computively expensive to do so.
         * An example: rectangle{x_min=y_min=0, x_max=ymax=10}, and
         * polyline{(5, 11), (8, 8), (11, 7), (8, 5), (11, 6), (12, 7), (9, 9), (5, 12)}
         */
        throw std::logic_error("PartitionedRectangle::compute_region(): results of vertices on border is unexpected");
    }
    region.is_region_on_right_side_of_polyline =
        is_region_on_right_side_of_polyline(vertices_of_region_on_border, idx_interior_polyline_on_border);

    return region;
}

bool RectangleSplitter::is_region_on_right_side_of_polyline(
    const std::vector<vertex_type_alias> &vertices_of_region_on_border, size_t idx_interior_polyline_on_border) const {
    if (vertices_of_region_on_border.size() < 2) {
        return false;
    }

    const auto *p1 = std::get_if<IntersectionPoint>(&vertices_of_region_on_border[0]);
    const auto *p2 = std::get_if<IntersectionPoint>(&vertices_of_region_on_border[1]);
    if (vertices_of_region_on_border.size() == 2) {
        // If a region has only two vertices on the border of the rectangle, it must have been split by
        // an interior polyline with both its start and its end on the same edge of the rectangle.
        // In such cases, vertices_on_border obtained from the splitting algorithm represents the edge on the rectangle,
        // not the interior polyline.
        // e.g., a region represented with vertices_on_border = [p1, p2], with the corresponding interior polyline
        // [p1, q1, ..., qn, p2] or [p2, r1, ..., rn, p1], the region would be represented as
        // p1-p2-q1-...-qn or p1-p2-r1-...-rn, respectively, for example as a boost polygon,
        // with p1->p2->q1->...->qn->p1 or p1->p2->r1->...->rn->p1 forming a cycle in clock-wise direction.
        // Thus, the region is on the right side of the polyline if the interior polyline starts with p2 and ends with
        // p1.
        bool p1_is_tail = !p1->is_head_of_interior_polyline_else_tail;
        bool p2_is_head = p2->is_head_of_interior_polyline_else_tail;
        return p2_is_head && p1_is_tail;
    }

    // otherwise, when an interior polyline presenting in the list of vertices on border of the region, it represents
    // the interior polyline itself, with vertices between the start and the end omitted.
    size_t idx_of_head = 0;
    size_t idx_of_tail = 0;
    for (size_t i = 0; i < vertices_of_region_on_border.size(); ++i) {
        if (const auto *vertex_on_border = std::get_if<IntersectionPoint>(&vertices_of_region_on_border[i])) {
            if (*vertex_on_border == IntersectionPoint{idx_interior_polyline_on_border, true}) {
                idx_of_head = i;
            }
            if (*vertex_on_border == IntersectionPoint{idx_interior_polyline_on_border, false}) {
                idx_of_tail = i;
            }
        }
    }

    return idx_of_tail == idx_of_head + 1 ||
           (idx_of_head == vertices_of_region_on_border.size() - 1 && idx_of_tail == 0);
}

Rectangle RectangleSplitter::compute_AABB_for_region(const Region &region) const {
    assert(bboxes_of_interior_polylines.size() == interior_polylines.size());
    assert(!bboxes_of_interior_polylines.empty());
    Rectangle bbox_of_region{0, 0, 0, 0};
    for (size_t interior_polyline_idx : region.interior_polyline_indices) {
        bbox_of_region.union_with_in_place(bboxes_of_interior_polylines[interior_polyline_idx]);
    }
    for (Corner corner : region.corners) {
        bbox_of_region.union_with_point_in_place(get_coordinates_of_vertex({corner}));
    }

    return bbox_of_region.intersect_with(rectangle);
}

std::vector<Rectangle> RectangleSplitter::get_AABBs_of_regions_on_right_side_of_polyline() const {
    std::vector<Region> regions = split_and_get_all_regions();
    std::vector<Rectangle> AABBs;
    for (const auto &region : regions) {
        if (region.is_region_on_right_side_of_polyline) {
            AABBs.push_back(compute_AABB_for_region(region));
        }
    }
    return AABBs;
}

std::vector<Rectangle> RectangleSplitter::get_AABBs_of_regions_on_left_side_of_polyline() const {
    std::vector<Region> regions = split_and_get_all_regions();
    std::vector<Rectangle> AABBs;
    for (const auto &region : regions) {
        if (!region.is_region_on_right_side_of_polyline) {
            AABBs.push_back(compute_AABB_for_region(region));
        }
    }
    return AABBs;
}

std::vector<Rectangle>
RectangleSplitter::get_AABBs_of_regions_on_same_side_of_polyline_as_point(const geometry::EigenPolyline &polyline,
                                                                          const Eigen::Vector2d &point) const {
    bool point_on_right_side_of_polyline = is_point_on_right_side_of_polyline(polyline, point);
    if (interior_polylines.empty()) {
        bool rect_on_right_side_of_polyline =
            is_point_on_right_side_of_polyline(polyline, {rectangle.x_min, rectangle.y_min});
        return point_on_right_side_of_polyline == rect_on_right_side_of_polyline ? std::vector{rectangle}
                                                                                 : std::vector<Rectangle>{};
    }
    return point_on_right_side_of_polyline ? get_AABBs_of_regions_on_right_side_of_polyline()
                                           : get_AABBs_of_regions_on_left_side_of_polyline();
}

std::vector<Rectangle>
RectangleSplitter::get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(const geometry::EigenPolyline &polyline,
                                                                              const Eigen::Vector2d &point) const {
    bool point_on_right_side_of_polyline = is_point_on_right_side_of_polyline(polyline, point);
    if (interior_polylines.empty()) {
        bool rect_on_right_side_of_polyline =
            is_point_on_right_side_of_polyline(polyline, {rectangle.x_min, rectangle.y_min});
        return point_on_right_side_of_polyline == rect_on_right_side_of_polyline ? std::vector<Rectangle>{}
                                                                                 : std::vector{rectangle};
    }
    return point_on_right_side_of_polyline ? get_AABBs_of_regions_on_left_side_of_polyline()
                                           : get_AABBs_of_regions_on_right_side_of_polyline();
}

bool RectangleSplitter::is_point_on_right_side_of_polyline(const geometry::EigenPolyline &polyline,
                                                           const Eigen::Vector2d &point) const {
    const Eigen::Vector2d v_polyline_start_to_end = polyline.back() - polyline.front();
    const Eigen::Vector2d v_polyline_start_to_point = point - polyline.front();
    double cross_prod_res = v_polyline_start_to_end.x() * v_polyline_start_to_point.y() -
                            v_polyline_start_to_end.y() * v_polyline_start_to_point.x();
    return cross_prod_res < 0;
}
