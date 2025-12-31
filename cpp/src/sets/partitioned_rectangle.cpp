#include "cr_reach_flow/sets/partitioned_rectangle.hpp"

#include <algorithm>

using namespace reach_flow::sets;

PartitionedRectangle::PartitionedRectangle(const Rectangle &rectangle, const geometry::EigenPolyline &polyline)
    : rectangle(rectangle), polyline(polyline) {
    // step 1: get intersection points
    std::vector<std::pair<size_t, size_t>> interior_polylines;
    std::vector<size_t> intersection_points_on_top_edge;
    std::vector<size_t> intersection_points_on_right_edge;
    std::vector<size_t> intersection_points_on_bottom_edge;
    std::vector<size_t> intersection_points_on_left_edge;
    rectangle.intersect_with_polyline(polyline, interior_polylines, intersection_points_on_top_edge,
                                      intersection_points_on_right_edge, intersection_points_on_bottom_edge,
                                      intersection_points_on_left_edge);

    // step 2: prepare a list of vertices to be split
    sort_intersection_point_lists(intersection_points_on_top_edge, intersection_points_on_right_edge,
                                  intersection_points_on_bottom_edge, intersection_points_on_left_edge);
    std::vector<vertex_type_alias> vertices_on_border =
        build_border_vertex_list(intersection_points_on_top_edge, intersection_points_on_right_edge,
                                 intersection_points_on_bottom_edge, intersection_points_on_left_edge);

    // step 3: split the list
    std::vector<std::optional<size_t>> next = compute_next_links(vertices_on_border, interior_polylines);
    const std::vector<std::vector<vertex_type_alias>> regions_temp =
        collect_vertices_on_border_for_each_region(vertices_on_border, next, interior_polylines);

    // step 4: get all vertices of each region
    const size_t n_regions = regions_temp.size();
    regions.reserve(n_regions);
    regions_on_right_side_of_polyline.reserve(n_regions);
    for (size_t i_region = 0; i_region < n_regions; ++i_region) {
        add_region_and_region_side_flag(interior_polylines, regions_temp[i_region]);
    }
}

void PartitionedRectangle::sort_intersection_point_lists(std::vector<size_t> &intersection_points_on_top_edge,
                                                         std::vector<size_t> &intersection_points_on_right_edge,
                                                         std::vector<size_t> &intersection_points_on_bottom_edge,
                                                         std::vector<size_t> &intersection_points_on_left_edge) const {
    // points on the top edge should be ordered from left to right, i.e., their x coords should be increasing
    std::ranges::sort(intersection_points_on_top_edge,
                      [this](size_t i1, size_t i2) { return polyline[i1].x() < polyline[i2].x(); });
    // points on the right edge should be ordered from top to bottom, i.e., their y coords should be decreasing
    std::ranges::sort(intersection_points_on_right_edge,
                      [this](size_t i1, size_t i2) { return polyline[i1].y() > polyline[i2].y(); });
    // points on the bottom edge should be ordered from right to left, i.e., their x coords should be decreasing
    std::ranges::sort(intersection_points_on_bottom_edge,
                      [this](size_t i1, size_t i2) { return polyline[i1].x() > polyline[i2].x(); });
    // points on the left edge should be ordered from bottom to top, i.e., their y coords should be increasing
    std::ranges::sort(intersection_points_on_left_edge,
                      [this](size_t i1, size_t i2) { return polyline[i1].y() < polyline[i2].y(); });
}

std::vector<PartitionedRectangle::vertex_type_alias>
PartitionedRectangle::build_border_vertex_list(const std::vector<size_t> &intersection_points_on_top_edge,
                                               const std::vector<size_t> &intersection_points_on_right_edge,
                                               const std::vector<size_t> &intersection_points_on_bottom_edge,
                                               const std::vector<size_t> &intersection_points_on_left_edge) const {
    /**
     * Constructing a vector with all vertices (including the 4 corners of the rectangle and all intersection points)
     * Points are ordered in clockwise direction
     * It is then split into different sublists, each representing one region independently
     * Additionally, each intersection point has a duplicated one in the list, and here's the reason:
     * An intersection point can appear in interior_polylines once or twice, twice if it is shared by two interior
     * polylines If a point appears in interior_polylines n times, it is shared by (n + 1) parts, and thus an extra one
     * is needed
     */
    std::vector<vertex_type_alias> vertices_on_border;
    const auto n_points = intersection_points_on_top_edge.size() + intersection_points_on_right_edge.size() +
                          intersection_points_on_bottom_edge.size() + intersection_points_on_left_edge.size();
    vertices_on_border.reserve(4 + n_points * 2);
    vertices_on_border.emplace_back(Corner::TopLeft);
    for (size_t i = 0; i < intersection_points_on_top_edge.size(); ++i) {
        size_t point_index = intersection_points_on_top_edge[i];
        vertices_on_border.emplace_back(point_index);
        if (i == 0 || intersection_points_on_top_edge[i - 1] != point_index) {
            vertices_on_border.emplace_back(point_index);
        }
    }
    vertices_on_border.emplace_back(Corner::TopRight);
    for (size_t i = 0; i < intersection_points_on_right_edge.size(); ++i) {
        size_t point_index = intersection_points_on_right_edge[i];
        vertices_on_border.emplace_back(point_index);
        if (i == 0 || intersection_points_on_right_edge[i - 1] != point_index) {
            vertices_on_border.emplace_back(point_index);
        }
    }
    vertices_on_border.emplace_back(Corner::BottomRight);
    for (size_t i = 0; i < intersection_points_on_bottom_edge.size(); ++i) {
        size_t point_index = intersection_points_on_bottom_edge[i];
        vertices_on_border.emplace_back(point_index);
        if (i == 0 || intersection_points_on_bottom_edge[i - 1] != point_index) {
            vertices_on_border.emplace_back(point_index);
        }
    }
    vertices_on_border.emplace_back(Corner::BottomLeft);
    for (size_t i = 0; i < intersection_points_on_left_edge.size(); ++i) {
        size_t point_index = intersection_points_on_left_edge[i];
        vertices_on_border.emplace_back(point_index);
        if (i == 0 || intersection_points_on_left_edge[i - 1] != point_index) {
            vertices_on_border.emplace_back(point_index);
        }
    }

    return vertices_on_border;
}

std::vector<std::optional<size_t>>
PartitionedRectangle::compute_next_links(const std::vector<vertex_type_alias> &vertices_on_border,
                                         const std::vector<std::pair<size_t, size_t>> &interior_polylines) const {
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

    // splitting the polygon with each interior_polyline
    for (auto pair : interior_polylines) {
        bool found_first = false;
        bool found_second = false;
        size_t first_index = 0;
        size_t second_index = 0;
        for (size_t i = 0; i < vertices_on_border.size(); ++i) {
            if (auto *vertex_on_border = std::get_if<size_t>(&vertices_on_border[i])) {
                if (!found_first && *vertex_on_border == pair.first) {
                    if (!next[i].has_value()) {
                        continue;
                    }
                    // we should find pair.first that is closest to pair.second in the list;
                    // if pair.second is not yet found, but pair.first is found, this means that pair.second comes after
                    // pair.first we should then try going to **the second last** occurrence of pair.first in the vector
                    // TODO: note that each intersection point can be shared by at most 2 interior polylines, and thus
                    // occurs at most 3 times with this information, these conditions can be further simplified
                    if (!found_second && i + 1 < vertices_on_border.size() && next[i + 1].has_value()) {
                        if (vertices_on_border[next[i + 1].value()] == vertices_on_border[i])
                            continue;
                    }
                    found_first = true;
                    next[i] = std::nullopt;
                    first_index = i;
                }
                if (!found_second && *vertex_on_border == pair.second) {
                    if (!next[i].has_value()) {
                        continue;
                    }
                    // we should find pair.second that is closest to pair.first in the list;
                    // if pair.first is not yet found, but pair.first is found, this means that pair.first comes after
                    // pair.second we should then try going to **the second last** occurrence of pair.second in the
                    // vector
                    if (!found_first && i + 1 < vertices_on_border.size() && next[i + 1].has_value()) {
                        if (vertices_on_border[next[i + 1].value()] == vertices_on_border[i])
                            continue;
                    }
                    found_second = true;
                    next[i] = std::nullopt;
                    second_index = i;
                }
                if (found_first && found_second) {
                    size_t smaller_index = std::min(first_index, second_index);
                    size_t larger_index = std::max(first_index, second_index);
                    next[smaller_index] = std::optional(larger_index + 1); // still in clock-wise direction
                    break;
                }
            }
        }
    }

    return next;
}

std::vector<std::vector<PartitionedRectangle::vertex_type_alias>>
PartitionedRectangle::collect_vertices_on_border_for_each_region(
    const std::vector<vertex_type_alias> &vertices_on_border, const std::vector<std::optional<size_t>> &next,
    const std::vector<std::pair<size_t, size_t>> &interior_polylines) const {
    // the polyline does not cross itself, thus, with each time it crosses the rectangle
    // (creating one interior polyline), one of the regions is split into two, adding one new region
    // thus the number of regions is interior_polylines.size() + 1
    const size_t n_regions = interior_polylines.size() + 1;

    // get the vertices in each region contained in vertex_on_border
    std::vector<std::vector<PartitionedRectangle::vertex_type_alias>> regions_temp_representation(n_regions);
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

void PartitionedRectangle::add_region_and_region_side_flag(
    const std::vector<std::pair<size_t, size_t>> &interior_polylines,
    const std::vector<vertex_type_alias> &vertices_on_border) {
    VertexSet set_of_vertices_on_border(vertices_on_border.begin(), vertices_on_border.end());
    std::vector<Eigen::Vector2d> region;

    // first, add corners of the rectangle contained in the region
    if (set_of_vertices_on_border.contains(TopLeft)) {
        region.emplace_back(rectangle.x_min, rectangle.y_max);
    }
    if (set_of_vertices_on_border.contains(TopRight)) {
        region.emplace_back(rectangle.x_max, rectangle.y_max);
    }
    if (set_of_vertices_on_border.contains(BottomRight)) {
        region.emplace_back(rectangle.x_max, rectangle.y_min);
    }
    if (set_of_vertices_on_border.contains(BottomLeft)) {
        region.emplace_back(rectangle.x_min, rectangle.y_min);
    }

    std::pair<size_t, size_t> interior_polyline_on_border;
    bool found_interior_polyline_on_border = false;

    // secondly, for each interior polyline, if both of its start and end are in the region,
    // add all points on the polyline into this region
    /**
     * Note: an interior polyline is part of the border of a region, if and only if both its start and end are in the
     * region. A short proof: if either of the start and the end is not shared with another interior polyline, this is
     * clear; if both the start (ps) and the end (pe) are shared with other interior polylines, e.g., p1-ps and pe-p2,
     * respectively, we prove that ps-pe is part of the border of this region by contradiction: Assume that the interior
     * polyline ps-pe is not part of the border of this region. Since ps is a vertex of this region, there must be an
     * interior polyline that is part of its border, which has to be p1-ps. Analoguosly, pe-p2 must also be part of the
     * border of this region. But a region with p1-ps and pe-p2 but not ps-pe on its border would have been partitioned
     * with ps-pe, forming two different regions. Contradiction.
     */
    for (auto pair : interior_polylines) {
        if (set_of_vertices_on_border.contains(pair.first) && set_of_vertices_on_border.contains(pair.second)) {
            for (size_t i = pair.first; i <= pair.second; ++i) {
                region.emplace_back(polyline[i]);
            }
            // storing the first interior polyline found for checking the polyline's orientation in this region
            if (!found_interior_polyline_on_border) {
                found_interior_polyline_on_border = true;
                interior_polyline_on_border = pair;
            }
        }
    }

    bool region_on_right_side = is_region_on_right_side_of_polyline(
        vertices_on_border, found_interior_polyline_on_border, interior_polyline_on_border);
    regions.emplace_back(region);
    regions_on_right_side_of_polyline.emplace_back(region_on_right_side);
}

bool PartitionedRectangle::is_region_on_right_side_of_polyline(
    const std::vector<vertex_type_alias> &vertices_on_border, bool found_interior_polyline_on_border,
    std::pair<size_t, size_t> interior_polyline_on_border) const {
    if (vertices_on_border.size() < 2) {
        return false;
    }

    if (!found_interior_polyline_on_border) {
        return is_point_on_right_side_of_polyline({rectangle.x_min, rectangle.y_min});
    }

    auto *p1 = std::get_if<size_t>(&vertices_on_border[0]);
    auto *p2 = std::get_if<size_t>(&vertices_on_border[1]);
    if (vertices_on_border.size() == 2 && p1 && p2) {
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
        return *p2 == interior_polyline_on_border.first && *p1 == interior_polyline_on_border.second;
    }
    // otherwise, when an interior polyline presenting in the list of vertices on border of the region, it represents
    // the interior polyline itself, with vertices between the start and the end omitted.

    size_t idx_of_first = 0;
    size_t idx_of_second = 0;
    for (size_t i = 0; i < vertices_on_border.size(); ++i) {
        if (auto *vertex_on_border = std::get_if<size_t>(&vertices_on_border[i])) {
            if (*vertex_on_border == interior_polyline_on_border.first) {
                idx_of_first = i;
            }
            if (*vertex_on_border == interior_polyline_on_border.second) {
                idx_of_second = i;
            }
        }
    }

    if (idx_of_second == idx_of_first + 1 || (idx_of_first == vertices_on_border.size() - 1 && idx_of_second == 0)) {
        return true;
    }
    return false;
}

bool PartitionedRectangle::is_point_on_right_side_of_polyline(Eigen::Vector2d p) const {
    const Eigen::Vector2d v_polyline_start_to_end = polyline[polyline.size() - 1] - polyline[0];
    const Eigen::Vector2d v_polyline_start_to_p = p - polyline[0];
    double cross_prod_res = v_polyline_start_to_end.x() * v_polyline_start_to_p.y() -
                            v_polyline_start_to_end.y() * v_polyline_start_to_p.x();
    return cross_prod_res < 0;
}

Rectangle PartitionedRectangle::compute_AABB_for_region(const std::vector<Eigen::Vector2d> &region) const {
    double min_x, min_y, max_x, max_y;

    auto min_x_it = std::ranges::min_element(region, [](auto const &p1, auto const &p2) { return p1.x() < p2.x(); });
    if (min_x_it != region.end()) {
        min_x = std::max(min_x_it->x(), rectangle.x_min);
    } else {
        min_x = rectangle.x_min;
    }

    auto min_y_it = std::ranges::min_element(region, [](auto const &p1, auto const &p2) { return p1.y() < p2.y(); });
    if (min_y_it != region.end()) {
        min_y = std::max(min_y_it->y(), rectangle.y_min);
    } else {
        min_y = rectangle.y_min;
    }

    auto max_x_it = std::ranges::max_element(region, [](auto const &p1, auto const &p2) { return p1.x() < p2.x(); });
    if (max_x_it != region.end()) {
        max_x = std::min(max_x_it->x(), rectangle.x_max);
    } else {
        max_x = rectangle.x_max;
    }

    auto max_y_it = std::ranges::max_element(region, [](auto const &p1, auto const &p2) { return p1.y() < p2.y(); });
    if (max_y_it != region.end()) {
        max_y = std::min(max_y_it->y(), rectangle.y_max);
    } else {
        max_y = rectangle.y_max;
    }

    return Rectangle{min_x, min_y, max_x, max_y};
}

std::vector<Rectangle> PartitionedRectangle::get_AABBs_of_regions_on_right_side_of_polyline() const {
    std::vector<Rectangle> AABBs;
    for (size_t i_regions = 0; i_regions < regions.size(); ++i_regions) {
        if (regions_on_right_side_of_polyline[i_regions]) {
            AABBs.push_back(compute_AABB_for_region(regions[i_regions]));
        }
    }
    return AABBs;
}

std::vector<Rectangle> PartitionedRectangle::get_AABBs_of_regions_on_left_side_of_polyline() const {
    std::vector<Rectangle> AABBs;
    for (size_t i_regions = 0; i_regions < regions.size(); ++i_regions) {
        if (!regions_on_right_side_of_polyline[i_regions]) {
            AABBs.push_back(compute_AABB_for_region(regions[i_regions]));
        }
    }
    return AABBs;
}

std::vector<Rectangle>
PartitionedRectangle::get_AABBs_of_regions_on_same_side_of_polyline_as_point(const Eigen::Vector2d &point) const {
    return is_point_on_right_side_of_polyline(point) ? get_AABBs_of_regions_on_right_side_of_polyline()
                                                     : get_AABBs_of_regions_on_left_side_of_polyline();
}

std::vector<Rectangle>
PartitionedRectangle::get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(const Eigen::Vector2d &point) const {
    return is_point_on_right_side_of_polyline(point) ? get_AABBs_of_regions_on_left_side_of_polyline()
                                                     : get_AABBs_of_regions_on_right_side_of_polyline();
}
