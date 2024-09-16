#include "cr_reach_flow/sets/polygon.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

using namespace reach_flow::sets;

Polygon::Polygon() : sorting_state(SortingState::unsorted), vec_vertices({}) {}

Polygon::Polygon(std::vector<Vertex> vec_vertices)
    : sorting_state(SortingState::unsorted), vec_vertices(std::move(vec_vertices)) {
    if (this->vec_vertices.size() < 3) {
        throw std::invalid_argument("A polygon requires at least 3 vertices.");
    }
    compute_bounding_box();
}

Polygon::Polygon(double x_min, double y_min, double x_max, double y_max)
    : sorting_state(SortingState::ccw_bottom_left_first),
      vec_vertices({{x_min, y_min}, {x_max, y_min}, {x_max, y_max}, {x_min, y_max}}) {
    compute_bounding_box();
}

Polygon::Polygon(std::tuple<double, double, double, double> const &rectangle)
    : Polygon(std::get<0>(rectangle), std::get<1>(rectangle), std::get<2>(rectangle), std::get<3>(rectangle)) {}

Polygon Polygon::from_boost_polygon(const polygon_type &boost_polygon) {
    std::vector<Vertex> vertices;
    vertices.reserve(boost_polygon.outer().size());
    for (auto const &point : boost_polygon.outer()) {
        vertices.emplace_back(point.x(), point.y());
    }
    return Polygon{vertices};
}

Polygon Polygon::convex_union(std::vector<Polygon> polygons) {
    if (polygons.empty()) {
        return {};
    }

    std::vector<Vertex> joined_vertices;
    joined_vertices.reserve(
        std::accumulate(polygons.begin(), polygons.end(), 0UL,
                        [](size_t sum, const Polygon &polygon) { return sum + polygon.vec_vertices.size(); }));

    for (auto &polygon : polygons) {
        std::ranges::move(polygon.vec_vertices, std::back_inserter(joined_vertices));
    }

    Polygon unified{joined_vertices};
    unified.convexify();
    return unified;
}

Vertex const &Polygon::get_vertex_with_cyclic_index(size_t i) const {
    assert(i >= 0);
    return vec_vertices[i % vec_vertices.size()];
}

void Polygon::add_vertex(Vertex vertex) {
    vec_vertices.emplace_back(vertex);
    update_bounding_box(vertex);
    sorting_state = SortingState::unsorted;
}

void Polygon::sort_vertices_left_to_right() {
    if (sorting_state == SortingState::left_to_right) {
        return;
    }

    std::sort(vec_vertices.begin(), vec_vertices.end(), [](Vertex const &vertex1, Vertex const &vertex2) {
        if (vertex1.x != vertex2.x) {
            return vertex1.x < vertex2.x;
        } else {
            return vertex1.y < vertex2.y;
        }
    });

    sorting_state = SortingState::left_to_right;
}

void Polygon::sort_vertices_bottom_left_first() {
    if (sorting_state == SortingState::ccw_bottom_left_first) {
        return;
    }
    convexify();
    assert(sorting_state == SortingState::ccw);

    // find bottom left element
    size_t min_i = 0;
    for (size_t i = 1; i < vec_vertices.size(); i++) {
        if (vec_vertices[min_i].y > vec_vertices[i].y) {
            min_i = i;
        } else if (vec_vertices[min_i].y == vec_vertices[i].y) {
            if (vec_vertices[min_i].x > vec_vertices[i].x) {
                min_i = i;
            }
        }
    }

    // swap all elements
    std::vector<Vertex> vertices_swap;
    vertices_swap.resize(vec_vertices.size());
    for (size_t i = 0; i < vec_vertices.size(); i++) {
        vertices_swap[i] = get_vertex_with_cyclic_index(min_i + i);
    }

    vec_vertices = vertices_swap;
    sorting_state = SortingState::ccw_bottom_left_first;
}

void Polygon::remove_duplicated_vertices() {
    // obtain unique vertices
    auto idx_last =
        std::unique(vec_vertices.begin(), vec_vertices.end(), [](Vertex const &vertex1, Vertex const &vertex2) {
            return vertex1.x == vertex2.x && vertex1.y == vertex2.y;
        });
    vec_vertices.erase(idx_last, vec_vertices.end());

    if (vec_vertices.size() > 1 && vec_vertices[vec_vertices.size() - 1].x == vec_vertices[0].x &&
        vec_vertices[vec_vertices.size() - 1].y == vec_vertices[0].y) {
        vec_vertices.erase(vec_vertices.begin());
    }
}

void Polygon::compute_bounding_box() {
    auto x_min = std::numeric_limits<double>::infinity();
    auto y_min = std::numeric_limits<double>::infinity();
    auto x_max = -std::numeric_limits<double>::infinity();
    auto y_max = -std::numeric_limits<double>::infinity();

    for (auto const &vertex : vec_vertices) {
        x_min = std::min(x_min, vertex.x);
        y_min = std::min(y_min, vertex.y);
        x_max = std::max(x_max, vertex.x);
        y_max = std::max(y_max, vertex.y);
    }

    box = {x_min, y_min, x_max, y_max};
}

void Polygon::convexify() {
    if (sorting_state == SortingState::ccw || sorting_state == SortingState::ccw_bottom_left_first) {
        return;
    }

    sort_vertices_left_to_right();
    remove_duplicated_vertices();

    if (vec_vertices.size() < 3) {
        sorting_state = SortingState::ccw;
        return;
    }

    auto cross = [](Vertex const &o, Vertex const &a, Vertex const &b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };

    size_t k = 0;
    std::vector<Vertex> hull(2 * vec_vertices.size());

    // Build lower hull
    for (auto &vertex : vec_vertices) {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], vertex) <= 0) {
            k--;
        }
        hull[k++] = vertex;
    }

    // Build upper hull
    size_t t = k + 1;
    for (int i = static_cast<int>(vec_vertices.size()) - 2; i >= 0; i--) {
        auto i_size = static_cast<size_t>(i);
        while (k >= t && cross(hull[k - 2], hull[k - 1], vec_vertices[i_size]) <= 0) {
            k--;
        }
        hull[k++] = vec_vertices[i_size];
    }

    hull.resize(k - 1); // modified from original version
    vec_vertices = hull;
    sorting_state = SortingState::ccw;
    compute_bounding_box();
}

/// Searches in counter-clockwise order through vertices for two vertices marked by index r and q:
/// vertex[q] is inside the intersected polyhedron, but its previous vertex not
/// vertex[r] is inside the intersected polyhedron, but its successor vertex not
/// If the intersected polyhedron is empty or equals the original one, then there is no valid q and r.
/// The new polygon is constructed using the vertices[r..q] plus the two intersections point with the halfspace.
void Polygon::intersect_halfspace(double a, double b, double c) {
    if (a == 0 and b == 0) {
        throw std::invalid_argument("Halfspace parameters are invalid.");
    }
    if (vec_vertices.empty()) {
        return;
    }

    bool any_inside = false;

    auto inside = [&a, &b, &c, &any_inside, this](std::size_t i) {
        bool ret = (a * vec_vertices[i].x + b * vec_vertices[i].y <= c);
        if (ret) {
            any_inside = true;
        }
        return ret;
    };

    // intersection between a line in parametric representation and another line
    // given by two points
    auto intersection = [&a, &b, &c](Vertex &pt1, Vertex &pt2) {
        double a21 = pt2.y - pt1.y;
        double a22 = -(pt2.x - pt1.x);
        double b2 = a21 * pt2.x + a22 * pt2.y;
        double detA = a * a22 - b * a21;

        return Vertex{(c * a22 - b2 * b) / detA, (a * b2 - a21 * c) / detA};
    };

    if (vec_vertices.size() == 1) {
        if (inside(0))
            return;
        else {
            vec_vertices.clear();
            sorting_state = SortingState::ccw;
            compute_bounding_box();
            return;
        }
    }

    int q = -1; // q is inside, prev(q) is not inside
    int r = -1; // r is inside, next(r) is not inside

    for (int i = 1; i < vec_vertices.size() - 1; i++) {
        if (inside(i)) {
            if (!inside(i - 1)) {
                q = i;
            }
            if (!inside(i + 1)) {
                r = i;
            }
        }
    }
    if (!inside(vec_vertices.size() - 1) && inside(0)) {
        q = 0;
    }
    if (!inside(vec_vertices.size() - 2) && inside(vec_vertices.size() - 1)) {
        q = static_cast<int>(vec_vertices.size()) - 1;
    }

    if (inside(vec_vertices.size() - 1) && !inside(0)) {
        r = static_cast<int>(vec_vertices.size()) - 1;
    }
    if (inside(0) && !inside(1)) {
        r = 0;
    }

    assert(q == -1 ? r == q : true); // if q==-1 then also r==-1
    if (q == -1) {
        if (any_inside)
            return;
        else {
            // polyhedron is empty
            vec_vertices.clear();
            sorting_state = SortingState::ccw;
            compute_bounding_box();
            return;
        }
    }

    int qq = q - 1 < 0 ? static_cast<int>(vec_vertices.size()) - 1 : q - 1; // qq = prev(q)
    int rr = r + 1 > vec_vertices.size() - 1 ? 0 : r + 1;                   // rr = next(rr)

    // create new polygon by taking i elements from old and add two intersection
    // points.
    // This is not correct if the polyhedron has only two vertices, but
    // "removeDuplicateVec2" corrects this.
    size_t n = (r >= q ? r - q + 1 : r + vec_vertices.size() - q + 1);
    std::vector<Vertex> vertices_new;
    vertices_new.reserve(n + 2);
    for (size_t i = 0; i < n; i++) {
        vertices_new.push_back(get_vertex_with_cyclic_index(q + i));
    }

    // add intersection points with halfspace
    vertices_new.emplace_back(intersection(vec_vertices[r], vec_vertices[rr]));
    vertices_new.emplace_back(intersection(vec_vertices[q], vec_vertices[qq]));

    vec_vertices = vertices_new;
    sorting_state = SortingState::ccw;
    remove_duplicated_vertices();
    compute_bounding_box();
}

void Polygon::minkowski_sum(Polygon &polygon_other) {
    if (this->empty() or polygon_other.empty()) {
        return;
    }

    auto polygon_sum = std::make_shared<Polygon>();
    std::vector<std::tuple<double, double>> vec_vertices_sum;
    // prepare for summation by convexify and sorting the vertices of the polygons
    sort_vertices_bottom_left_first();
    polygon_other.sort_vertices_bottom_left_first();

    auto vertices_self = this->vertices();
    auto vertices_other = polygon_other.vertices();
    auto const num_vertices_self = vertices_self.size();
    auto const num_vertices_other = vertices_other.size();
    bool reach_end_self = false, reach_end_other = false;
    size_t idx_self = 0, idx_other = 0;

    Vertex vector_self, vector_other;
    while (true) {
        polygon_sum->add_vertex(get_vertex_with_cyclic_index(idx_self) +
                                polygon_other.get_vertex_with_cyclic_index(idx_other));
        vector_self = get_vertex_with_cyclic_index(idx_self + 1) - get_vertex_with_cyclic_index(idx_self);
        vector_other = polygon_other.get_vertex_with_cyclic_index(idx_other + 1) -
                       polygon_other.get_vertex_with_cyclic_index(idx_other);

        if (reach_end_self)
            idx_other++;

        else if (reach_end_other)
            idx_self++;

        else {
            if (Vertex::compare_angle(vector_self, vector_other))
                idx_self++;

            else if (Vertex::compare_angle(vector_other, vector_self))
                idx_other++;

            else {
                idx_self++;
                idx_other++;
            }
        }

        if (idx_self >= num_vertices_self) {
            reach_end_self = true;
            idx_self = 0;
        }

        if (idx_other >= num_vertices_other) {
            reach_end_other = true;
            idx_other = 0;
        }

        if (reach_end_self and reach_end_other) {
            break;
        }
    }

    polygon_sum->remove_duplicated_vertices();

    vec_vertices.clear();
    vec_vertices = polygon_sum->vertices();
    sorting_state = SortingState::ccw_bottom_left_first;
    compute_bounding_box();
}

void Polygon::linear_mapping(double a11, double a12, double a21, double a22) {
    for (auto &vertex : vec_vertices) {
        double tmp = a11 * vertex.x + a12 * vertex.y;
        vertex.y = a21 * vertex.x + a22 * vertex.y;
        vertex.x = tmp;
    }
    sorting_state = SortingState::unsorted; // FIXME: previously, this was set to ccw, but I don't think the order is
                                            // preserved by a linear mapping
    compute_bounding_box();
}

bool Polygon::bb_intersects(const Polygon &other) const {
    return x_min() <= other.x_max() && x_max() >= other.x_min() && y_min() <= other.y_max() && y_max() >= other.y_min();
}

bool Polygon::contains_point(double x, double y) const {
    constexpr double tolerance = 1e-5;

    // Ray casting algorithm to determine if point is inside polygon
    int intersections = 0;
    for (size_t i = 0; i < vec_vertices.size(); i++) {
        auto const &cur = vec_vertices[i];
        // If the point matches a vertex, then it is inside
        if (std::abs(cur.x - x) < tolerance && std::abs(cur.y - y) < tolerance) {
            return true;
        }
        auto const &next = vec_vertices[(i + 1) % vec_vertices.size()];
        // If point is not between the x coordinates of the vertices, then it cannot intersect the edge
        if (x < fmin(cur.x, next.x) || x > fmax(cur.x, next.x)) {
            continue;
        }
        // Cast ray from point to top and check if it intersects the edge between cur and next
        auto m = (next.y - cur.y) / (next.x - cur.x);
        auto t = cur.y - m * cur.x;
        // Using > here to count points on an edge as inside
        if (m * x + t > y) {
            intersections++;
        }
    }
    // If we intersect an edge an odd number of times, the point is inside the polygon
    return intersections % 2 == 1;
}

bool Polygon::approx_equal(Polygon &other, double epsilon) {
    if (vec_vertices.size() != other.vec_vertices.size()) {
        return false;
    }

    sort_vertices_bottom_left_first();
    other.sort_vertices_bottom_left_first();

    for (size_t i = 0; i < vec_vertices.size(); i++) {
        if (std::abs(vec_vertices[i].x - other.vec_vertices[i].x) > epsilon ||
            std::abs(vec_vertices[i].y - other.vec_vertices[i].y) > epsilon) {
            return false;
        }
    }

    return true;
}
