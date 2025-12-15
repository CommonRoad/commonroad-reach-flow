#include "cr_reach_flow/sets/rectangle.hpp"

#include <boost/graph/adjacency_list.hpp>
#include <boost/polygon/polygon.hpp>

#include <boost/graph/connected_components.hpp>
#include <cmath>
#include <set>

using namespace reach_flow::sets;

double Rectangle::diagonal() const { return sqrt(diagonal_squared()); }

double Rectangle::diagonal_squared() const { return pow(length(), 2) + pow(width(), 2); }

bool Rectangle::intersects(const std::shared_ptr<Shape> &shape) const {
    switch (shape->getType()) {
        //    case ShapeType::rectangle: {
        //        auto [x, y] = shape->getCenter(); // TODO: Rectangles do not have a center in the env model!?
        //        auto length = shape->getLength();
        //        auto width = shape->getWidth();
        //        return intersects(Rectangle{x - length / 2, y - width / 2, x + length / 2, y + width / 2});
        //    }
    case ShapeType::circle: {
        auto [x, y] = shape->getCenter();
        auto radius = shape->getRadius();

        // Distance between the closest point of the rectangle and circle center
        auto distance_x = x - std::clamp(x, x_min, x_max);
        auto distance_y = y - std::clamp(y, y_min, y_max);

        return distance_x * distance_x + distance_y * distance_y <= radius * radius;
    }
    default:
        throw std::invalid_argument("Shape type not supported");
    }
}

std::vector<std::unordered_set<size_t>> Rectangle::connected_components(const std::vector<Rectangle> &rectangles) {
    constexpr double enlargement_coeff = 10e2;
    auto num_rectangles = rectangles.size();

    // Use boost to compute the connectivity between the rectangles
    boost::polygon::connectivity_extraction_90<int64_t> conn_ext;
    for (const auto &rectangle : rectangles) {
        conn_ext.insert(boost::polygon::rectangle_data<int64_t>{
            static_cast<int64_t>(std::floor(rectangle.x_min * enlargement_coeff)),
            static_cast<int64_t>(std::floor(rectangle.y_min * enlargement_coeff)),
            static_cast<int64_t>(std::ceil(rectangle.x_max * enlargement_coeff)),
            static_cast<int64_t>(std::ceil(rectangle.y_max * enlargement_coeff))});
    }

    // Create the connectivity graph
    std::vector<std::set<size_t>> connectivity;
    connectivity.resize(num_rectangles);
    conn_ext.extract(connectivity);
    boost::adjacency_list<boost::vecS, boost::vecS, boost::bidirectionalS> conn_graph{num_rectangles};
    for (size_t src = 0; src < num_rectangles; ++src) {
        for (const auto &dst : connectivity[src]) {
            boost::add_edge(src, dst, conn_graph);
        }
    }

    // Find the connected components in the connectivity graph
    std::vector<size_t> components;
    components.resize(num_rectangles);
    auto num_components = static_cast<size_t>(boost::connected_components(
        conn_graph,
        boost::make_iterator_property_map(components.begin(), boost::get(boost::vertex_index, conn_graph))));

    // Convert to a list of sets
    std::vector<std::unordered_set<size_t>> connected_components;
    connected_components.resize(num_components);
    for (size_t i = 0; i < num_rectangles; ++i) {
        connected_components[components[i]].insert(i);
    }

    return connected_components;
}

void Rectangle::intersect_with_polyline(const geometry::EigenPolyline &polyline,
                                        std::vector<std::pair<size_t, size_t>> &out_interior_polylines,
                                        std::vector<size_t> &out_intersection_points_on_top_edge,
                                        std::vector<size_t> &out_intersection_points_on_right_edge,
                                        std::vector<size_t> &out_intersection_points_on_bottom_edge,
                                        std::vector<size_t> &out_intersection_points_on_left_edge) const {
    if (contains(polyline.front()) || contains(polyline.back())) {
        throw std::invalid_argument("Polyline must start and end outside the rectangle.");
    }

    bool inside = false;
    std::pair<size_t, size_t> part_index{0, 0};

    // the 0-th point is skipped -- it is assumed to be outside the rectangle
    for (size_t i = 1; i < polyline.size(); ++i) {
        bool point_inside = contains(polyline[i]);
        if (inside != point_inside) {
            size_t p_out, p_in;
            if (!inside && point_inside) { // polyline "enters" rectangle
                inside = true;
                part_index.first = i - 1;
                p_out = i - 1;
                p_in = i;
            } else { // polyline "leaves" rectangle
                inside = false;
                part_index.second = i;
                out_interior_polylines.emplace_back(part_index);
                p_out = i;
                p_in = i - 1;
            }

            if (polyline[p_out].x() < x_min && polyline[p_in].x() >= x_min) {
                out_intersection_points_on_left_edge.emplace_back(p_out);
            } else if (polyline[p_out].x() > x_max && polyline[p_in].x() <= x_max) {
                out_intersection_points_on_right_edge.emplace_back(p_out);
            } else if (polyline[p_out].y() < y_min && polyline[p_in].y() >= y_min) {
                out_intersection_points_on_bottom_edge.emplace_back(p_out);
            } else if (polyline[p_out].y() > y_max && polyline[p_in].y() <= y_max) {
                out_intersection_points_on_top_edge.emplace_back(p_out);
            }
        }
    }
}

std::vector<Rectangle> Rectangle::split_with_polyline(const geometry::EigenPolyline &polyline) const {
    const Splitter splitter(*this, polyline);
    return splitter.split();
}

void Rectangle::Splitter::sort_intersection_point_lists(std::vector<size_t> &intersection_points_on_top_edge,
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

std::vector<Rectangle::Splitter::vertex_type_alias>
Rectangle::Splitter::build_border_vertex_list(const std::vector<size_t> &intersection_points_on_top_edge,
                                              const std::vector<size_t> &intersection_points_on_right_edge,
                                              const std::vector<size_t> &intersection_points_on_bottom_edge,
                                              const std::vector<size_t> &intersection_points_on_left_edge) const {
    /**
     * Constructing a vector with all vertices (including the 4 corners of the rectangle and all intersection points)
     * Points are ordered in clockwise direction
     * It is then split into different sublists, each representing one part independently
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
Rectangle::Splitter::compute_next_links(const std::vector<vertex_type_alias> &vertices_on_border,
                                        const std::vector<std::pair<size_t, size_t>> &interior_polylines) const {
    /**
     * the vector next stores for each vertex on border the index (in vertices_on_border) of its next vertex on some
     * part example: (TL is short for TopLeft, TR TopRight, and so on) vertices_on_border = [TL, 3, 3, TR, 5, 5, BR, BL]
     *              next1 = [1, 2, 3, 4, 5, 6, 7, None]
     *              next2 = [1, 5, 3, 4, None, 6, 7, None]
     * with next1, vertices_on_border is not yet split;
     * with next2, it is split into two parts: TL-3-5-BR-BL and 3-TR-5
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
                    found_first = true;
                    next[i] = std::nullopt;
                    first_index = i;
                }
                if (!found_second && *vertex_on_border == pair.second) {
                    if (!next[i].has_value()) {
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

std::vector<Rectangle::Splitter::VertexSet> Rectangle::Splitter::collect_vertices_on_border_for_each_region(
    const std::vector<vertex_type_alias> &vertices_on_border, const std::vector<std::optional<size_t>> &next,
    const std::vector<std::pair<size_t, size_t>> &interior_polylines) const {
    // the polyline does not cross itself, thus, with each time it crosses the rectangle
    // (creating one interior polyline), one of the regions is split into two, adding one new region
    // thus the number of regions is interior_polylines.size() + 1
    const size_t n_regions = interior_polylines.size() + 1;

    // get the vertices in each region contained in vertex_on_border
    std::vector<VertexSet> regions_temp_representation(n_regions);
    std::vector visited(vertices_on_border.size(), false);
    for (size_t i = 0; i < n_regions; ++i) {
        size_t index = 0;
        // find the start of a new part
        while (visited[index]) {
            ++index;
        }
        // iterate the vertices belonging to this part according to the vector next
        while (true) {
            regions_temp_representation[i].insert(vertices_on_border[index]);
            visited[index] = true;
            if (!next[index].has_value())
                break;
            index = next[index].value();
        }
    }

    return regions_temp_representation;
}

std::vector<Eigen::Vector2d>
Rectangle::Splitter::get_all_vertices_of_region(const std::vector<std::pair<size_t, size_t>> &interior_polylines,
                                                const VertexSet &vertices_on_border) const {

    std::vector<Eigen::Vector2d> region;

    // first, add corners of the rectangle contained in the part
    if (vertices_on_border.contains(TopLeft)) {
        region.emplace_back(rectangle.x_min, rectangle.y_max);
    }
    if (vertices_on_border.contains(TopRight)) {
        region.emplace_back(rectangle.x_max, rectangle.y_max);
    }
    if (vertices_on_border.contains(BottomRight)) {
        region.emplace_back(rectangle.x_max, rectangle.y_min);
    }
    if (vertices_on_border.contains(BottomLeft)) {
        region.emplace_back(rectangle.x_min, rectangle.y_min);
    }
    // for each interior polyline, if both of its start and end are in the part,
    // add all points on the polyline into this part
    for (auto pair : interior_polylines) {
        if (vertices_on_border.contains(pair.first) && vertices_on_border.contains(pair.second)) {
            for (size_t i = pair.first; i <= pair.second; ++i) {
                region.emplace_back(polyline[i]);
            }
        }
    }

    return region;
}

Rectangle Rectangle::Splitter::compute_AABB_for_region(const std::vector<Eigen::Vector2d> &region) const {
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

std::vector<Rectangle> Rectangle::Splitter::split() const {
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
    std::vector<VertexSet> regions_temp =
        collect_vertices_on_border_for_each_region(vertices_on_border, next, interior_polylines);

    // step 4: get all vertices of each region
    const size_t n_regions = regions_temp.size();

    std::vector<std::vector<Eigen::Vector2d>> regions(n_regions);
    for (size_t i_region = 0; i_region < n_regions; ++i_region) {
        regions[i_region] = get_all_vertices_of_region(interior_polylines, regions_temp[i_region]);
    }

    // step 5: compute axis-aligned bounding-boxes for all regions
    std::vector<Rectangle> regions_AABB(n_regions);
    for (size_t i_region = 0; i_region < n_regions; ++i_region) {
        regions_AABB[i_region] = compute_AABB_for_region(regions[i_region]);
    }

    return regions_AABB;
}
