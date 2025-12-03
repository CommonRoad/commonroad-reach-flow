#include "cr_reach_flow/sets/rectangle.hpp"

#include "commonroad_cpp/geometry/types.h"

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

std::vector<std::pair<size_t, size_t>> Rectangle::intersect_with_polyline(geometry::EigenPolyline polyline) const {
    if (contains(polyline.front()) || contains(polyline.back())) {
        throw std::invalid_argument("Polyline must start and end outside the rectangle.");
    }

    bool inside = false;
    std::pair<size_t, size_t> part_index{0, 0};
    std::vector<std::pair<size_t, size_t>> interior_polylines;

    for (size_t i = 0; i < polyline.size(); ++i) {
        bool point_inside = contains(polyline[i]);
        if (!inside && point_inside) {
            inside = true;
            part_index.first = i;
        } else if (inside && !point_inside) {
            inside = false;
            part_index.second = i;
            interior_polylines.emplace_back(part_index);
        }
    }
}

std::vector<Rectangle> Rectangle::split_with_polyline(geometry::EigenPolyline polyline) const {
    auto interior_polylines = intersect_with_polyline(polyline);

    enum Corner { TopLeft, TopRight, BottomRight, BottomLeft };
    /*
     * This type alias is used for representing the vertices of the different parts of the rectangle
     * divided by the polyline. It is an internal, temporary construct.
     * A vertex of a part may be either a corner of the rectangle, or one of the intersection points
     * between the polyline and the rectangle (which are approximated using the point in the polyline
     * with the corresponding index).
     */
    using vertex_type_alias = std::variant<Corner, size_t>;

    // each part is represented by a circular linked list of vertex, ordered in clockwise direction
    std::list<std::list<vertex_type_alias>> parts(interior_polylines.size() + 1);
    // the polyline is not self crossing, and it starts and ends outside the rectangle
    // thus, it is guaranteed that it splits the rectangle into (number of polyline segments within the rectangle + 1)
    // parts

    // initially, there is only one part: TopLeft->TopRight->BottomRight->BottomLeft
    std::list<vertex_type_alias> rectangle{TopLeft, TopRight, BottomRight, BottomLeft};
    parts.emplace_back(rectangle);
}
