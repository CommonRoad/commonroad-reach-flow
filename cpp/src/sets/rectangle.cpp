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
