#include "cr_reach_flow/sets/polygon.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <ranges>
#include <stdexcept>

using namespace reach_flow::sets;

namespace bg = boost::geometry;

ReachPolygon::ReachPolygon(BoostPolygon boost_polygon) : boost_polygon(std::move(boost_polygon)) {
    compute_bounding_box();
}

ReachPolygon::ReachPolygon(std::vector<Vertex> vertices) {
    if (vertices.size() < 3) {
        throw std::invalid_argument("A non-empty polygon requires at least 3 vertices.");
    }
    boost_polygon.outer().reserve(vertices.size());
    std::ranges::move(vertices, std::back_inserter(boost_polygon.outer()));
    bg::correct(boost_polygon); // Reorder the vertices if necessary
    compute_bounding_box();
}

ReachPolygon::ReachPolygon(double x_min, double y_min, double x_max, double y_max)
    : ReachPolygon(std::vector<Vertex>{{x_min, y_min}, {x_max, y_min}, {x_max, y_max}, {x_min, y_max}}) {}

ReachPolygon::ReachPolygon(const std::tuple<double, double, double, double> &rectangle)
    : ReachPolygon(std::get<0>(rectangle), std::get<1>(rectangle), std::get<2>(rectangle), std::get<3>(rectangle)) {}

const Vertex &ReachPolygon::get_vertex_mod(const int idx) const {
    const int num_vertices = static_cast<int>(boost_polygon.outer().size());
    // We need to remainder operations, since we have: -1 % 5 = -1 and not 4 (as for example in Python)
    return boost_polygon.outer()[(idx % num_vertices + num_vertices) % num_vertices];
}

size_t ReachPolygon::vertex_idx_bottom_left() const {
    return std::distance(std::ranges::min_element(boost_polygon.outer()), boost_polygon.outer().begin());
}

bool ReachPolygon::empty() const { return bg::is_empty(boost_polygon); }

const std::vector<Vertex> &ReachPolygon::vertices() const { return boost_polygon.outer(); }

ReachPolygon ReachPolygon::convex_union(std::vector<ReachPolygon> polygons) {
    if (polygons.empty()) {
        return {};
    }

    bg::model::multi_polygon<BoostPolygon> multi_polygon;
    multi_polygon.reserve(polygons.size());
    std::ranges::move(polygons | std::views::transform([](const auto &polygon) { return polygon.boost_polygon; }),
                      std::back_inserter(multi_polygon));

    BoostPolygon unified;
    bg::convex_hull(multi_polygon, unified);
    return ReachPolygon{unified};
}

void ReachPolygon::compute_bounding_box() { bg::envelope(boost_polygon, box); }

void ReachPolygon::convexify() {
    BoostPolygon convex_hull;
    bg::convex_hull(boost_polygon, convex_hull);
    boost_polygon = std::move(convex_hull);
    compute_bounding_box();
}

void ReachPolygon::intersect_halfspace(double a, double b, double c) {
    // Searches in counter-clockwise order through vertices for two vertices marked by index r and q:
    // vertex[q] is inside the intersected polyhedron, but its previous vertex not
    // vertex[r] is inside the intersected polyhedron, but its successor vertex not
    // If the intersected polyhedron is empty or equals the original one, then there is no valid q and r.
    // The new polygon is constructed using the vertices[r..q] plus the two intersections point with the halfspace.

    if (a == 0 && b == 0) {
        throw std::invalid_argument("Halfspace parameters are invalid.");
    }

    if (empty()) {
        return;
    }

    auto &vertices = boost_polygon.outer();

    auto any_inside = false;

    auto inside = [this, &a, &b, &c, &any_inside](const int idx) {
        const auto &vertex = get_vertex_mod(idx);
        const auto ret = a * vertex.x + b * vertex.y <= c;
        if (ret) {
            any_inside = true;
        }
        return ret;
    };

    // intersection between a line in parametric representation and another line
    // given by two points
    auto intersection = [&a, &b, &c](const Vertex &pt1, const Vertex &pt2) {
        const auto a21 = pt2.y - pt1.y;
        const auto a22 = -(pt2.x - pt1.x);
        const auto b2 = a21 * pt2.x + a22 * pt2.y;
        const auto detA = a * a22 - b * a21;

        return Vertex{(c * a22 - b2 * b) / detA, (a * b2 - a21 * c) / detA};
    };

    int q = -1; // q is inside, prev(q) is not inside
    int r = -1; // r is inside, next(r) is not inside

    const auto num_vertices = vertices.size();
    for (int i = 0; i < static_cast<int>(num_vertices); i++) {
        if (inside(i)) {
            if (!inside(i - 1)) {
                q = i;
            }
            if (!inside(i + 1)) {
                r = i;
            }
        }
    }

    assert(q == -1 ? r == q : true); // if q == -1 then also r == -1
    if (q == -1) {
        if (any_inside) {
            // Don't need to compute bounding box, as we did not change the polygon
            return;
        }
        // polyhedron is empty
        vertices.clear();
        vertices.shrink_to_fit();
        compute_bounding_box();
        return;
    }

    // Create new polygon by taking n elements from old and adding two intersection points.
    const int n = r >= q ? r - q + 1 : r + static_cast<int>(vertices.size()) - q + 1;
    std::vector<Vertex> vertices_new;
    vertices_new.reserve(n + 2);
    // add intersection points with halfspace
    vertices_new.emplace_back(intersection(vertices[r], get_vertex_mod(r + 1)));
    vertices_new.emplace_back(intersection(vertices[q], get_vertex_mod(q - 1)));
    // add vertices from old polygon
    for (int i = 0; i < n; i++) {
        vertices_new.emplace_back(get_vertex_mod(q + i));
    }

    // Write the result to the backing boost polygon
    vertices.clear();
    vertices.reserve(vertices_new.size());
    std::ranges::move(vertices_new, std::back_inserter(vertices));
    vertices.shrink_to_fit();
    // Remove duplicate vertices (might be introduced by the intersection points)
    bg::unique(boost_polygon);
    bg::correct(boost_polygon);
    compute_bounding_box();
}

void ReachPolygon::minkowski_sum(const ReachPolygon &other) {
    // See https://cp-algorithms.com/geometry/minkowski.html for a detailed explanation of the algorithm.

    if (this->empty() || other.empty()) {
        return;
    }

    const int bottom_left_self = static_cast<int>(vertex_idx_bottom_left());
    const int bottom_left_other = static_cast<int>(other.vertex_idx_bottom_left());

    auto &vertices_self = boost_polygon.outer();
    const auto &vertices_other = other.boost_polygon.outer();

    const int num_vertices_self = static_cast<int>(vertices_self.size());
    const int num_vertices_other = static_cast<int>(vertices_other.size());

    auto reach_end_self = false;
    auto reach_end_other = false;

    int idx_self = bottom_left_self;
    int idx_other = bottom_left_other;

    std::vector<Vertex> vertices_sum;
    while (true) {
        vertices_sum.emplace_back(get_vertex_mod(idx_self) + other.get_vertex_mod(idx_other));

        if (reach_end_self && reach_end_other) {
            break;
        }

        const auto vector_self = get_vertex_mod(idx_self + 1) - get_vertex_mod(idx_self);
        const auto vector_other = other.get_vertex_mod(idx_other + 1) - other.get_vertex_mod(idx_other);

        if (reach_end_self) {
            idx_other++;
        } else if (reach_end_other) {
            idx_self++;
        } else {
            if (Vertex::compare_angle(vector_self, vector_other)) {
                idx_self++;
            } else if (Vertex::compare_angle(vector_other, vector_self)) {
                idx_other++;
            } else {
                idx_self++;
                idx_other++;
            }
        }

        reach_end_self = idx_self - bottom_left_self >= num_vertices_self;
        reach_end_other = idx_other - bottom_left_other >= num_vertices_other;
    }

    // Write the result to the backing boost polygon
    vertices_self.clear();
    vertices_self.reserve(vertices_sum.size());
    std::ranges::move(vertices_sum, std::back_inserter(vertices_self));
    bg::correct(boost_polygon);
    compute_bounding_box();
}

void ReachPolygon::linear_mapping(const double a11, const double a12, const double a21, const double a22) {
    for (auto &vertex : boost_polygon.outer()) {
        const double tmp = a11 * vertex.x + a12 * vertex.y;
        vertex.y = a21 * vertex.x + a22 * vertex.y;
        vertex.x = tmp;
    }
    bg::correct(boost_polygon);
    compute_bounding_box();
}

bool ReachPolygon::bb_intersects(const ReachPolygon &other) const { return bg::intersects(box, other.box); }

bool ReachPolygon::intersects(const ReachPolygon &other) const {
    return bg::intersects(boost_polygon, other.boost_polygon);
}

bool ReachPolygon::interior_intersects(const ReachPolygon &other) const {
    constexpr auto interior_intersects_mask = bg::de9im::static_mask<'T'>{};
    return bg::relate(boost_polygon, other.boost_polygon, interior_intersects_mask);
}

bool ReachPolygon::contains(const ReachPolygon &other) const {
    return bg::covered_by(other.boost_polygon, boost_polygon);
}

bool ReachPolygon::contains(const Vertex &point) const { return bg::covered_by(point, boost_polygon); }

bool ReachPolygon::approx_equal(const ReachPolygon &other, const double epsilon) const {
    if (boost_polygon.outer().size() != other.boost_polygon.outer().size()) {
        return false;
    }

    const int own_bottom_left = static_cast<int>(vertex_idx_bottom_left());
    const int other_bottom_left = static_cast<int>(other.vertex_idx_bottom_left());

    for (int i = 0; i < static_cast<int>(boost_polygon.outer().size()); i++) {
        const auto &own_vertex = get_vertex_mod(own_bottom_left + i);
        const auto &other_vertex = other.get_vertex_mod(other_bottom_left + i);
        if (std::abs(own_vertex.x - other_vertex.x) > epsilon || std::abs(own_vertex.y - other_vertex.y) > epsilon) {
            return false;
        }
    }

    return true;
}
