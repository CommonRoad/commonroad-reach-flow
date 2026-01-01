#include "cr_reach_flow/sets/rectangle.hpp"

#include <boost/graph/adjacency_list.hpp>
#include <boost/polygon/polygon.hpp>

#include "cr_reach_flow/sets/partitioned_rectangle.hpp"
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
        bool point_inside = contains_strict(polyline[i]);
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

            if (polyline[p_out].x() <= x_min && polyline[p_in].x() > x_min) {
                out_intersection_points_on_left_edge.emplace_back(p_out);
            } else if (polyline[p_out].x() >= x_max && polyline[p_in].x() < x_max) {
                out_intersection_points_on_right_edge.emplace_back(p_out);
            } else if (polyline[p_out].y() <= y_min && polyline[p_in].y() > y_min) {
                out_intersection_points_on_bottom_edge.emplace_back(p_out);
            } else if (polyline[p_out].y() >= y_max && polyline[p_in].y() < y_max) {
                out_intersection_points_on_top_edge.emplace_back(p_out);
            }
        }
    }
}

std::vector<Rectangle> Rectangle::split_with_polyline_and_get_regions_on_same_side_of_polyline_as_point(
    const geometry::EigenPolyline &polyline, const Eigen::Vector2d &point) const {
    const PartitionedRectangle partitioned_rectangle(*this, polyline);
    return partitioned_rectangle.get_AABBs_of_regions_on_same_side_of_polyline_as_point(point);
}

std::vector<Rectangle> Rectangle::split_with_polyline_and_get_regions_on_opposite_side_of_polyline_as_point(
    const geometry::EigenPolyline &polyline, const Eigen::Vector2d &point) const {
    const PartitionedRectangle partitioned_rectangle(*this, polyline);
    return partitioned_rectangle.get_AABBs_of_regions_on_opposite_side_of_polyline_as_point(point);
}
