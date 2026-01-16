#include "cr_reach_flow/sets/base_set.hpp"

#include <ranges>

using namespace reach_flow::sets;

BaseSet::BaseSet(ReachPolygon polygon_lon, ReachPolygon polygon_lat)
    : polygon_lon(std::move(polygon_lon)), polygon_lat(std::move(polygon_lat)) {}

Rectangle BaseSet::position_rectangle() const {
    return {.x_min = p_lon_min(), .y_min = p_lat_min(), .x_max = p_lon_max(), .y_max = p_lat_max()};
}

BaseSet BaseSet::convex_union(std::vector<BaseSet> sets) {
    if (sets.empty()) {
        return {};
    }

    std::vector<ReachPolygon> lon_polygons;
    lon_polygons.reserve(sets.size());
    std::ranges::move(sets | std::views::transform([](const BaseSet &set) { return set.polygon_lon; }),
                      std::back_inserter(lon_polygons));

    std::vector<ReachPolygon> lat_polygons;
    lat_polygons.reserve(sets.size());
    std::ranges::move(sets | std::views::transform([](const BaseSet &set) { return set.polygon_lat; }),
                      std::back_inserter(lat_polygons));

    return {ReachPolygon::convex_union(lon_polygons), ReachPolygon::convex_union(lat_polygons)};
}

bool BaseSet::approx_equal(const BaseSet &other, double epsilon) const {
    return polygon_lon.approx_equal(other.polygon_lon, epsilon) && polygon_lat.approx_equal(other.polygon_lat);
}

bool BaseSet::intersects(const BaseSet &other) const {
    return polygon_lon.intersects(other.polygon_lon) && polygon_lat.intersects(other.polygon_lat);
}

bool BaseSet::interior_intersects(const BaseSet &other) const {
    return polygon_lon.interior_intersects(other.polygon_lon) && polygon_lat.interior_intersects(other.polygon_lat);
}

bool BaseSet::contains(const BaseSet &other) const {
    return polygon_lon.contains(other.polygon_lon) && polygon_lat.contains(other.polygon_lat);
}

bool BaseSet::contains(double p_lon, double p_lat, double v_lon, double v_lat) const {
    return polygon_lon.contains({p_lon, v_lon}) && polygon_lat.contains({p_lat, v_lat});
}

void BaseSet::clamp_p_lon_min(double min_value) {
    if (_is_halfspace_intersection_necessary(p_lon_min(), min_value, false)) {
        polygon_lon.intersect_halfspace(-1, 0, -min_value);
    }
}

void BaseSet::clamp_p_lon_max(double max_value) {
    if (_is_halfspace_intersection_necessary(p_lon_max(), max_value, true)) {
        polygon_lon.intersect_halfspace(1, 0, max_value);
    }
}

void BaseSet::clamp_v_lon_min(double min_value) {
    if (_is_halfspace_intersection_necessary(v_lon_min(), min_value, false)) {
        polygon_lon.intersect_halfspace(0, -1, -min_value);
    }
}

void BaseSet::clamp_v_lon_max(double max_value) {
    if (_is_halfspace_intersection_necessary(v_lon_max(), max_value, true)) {
        polygon_lon.intersect_halfspace(0, 1, max_value);
    }
}

void BaseSet::clamp_p_lat_min(double min_value) {
    if (_is_halfspace_intersection_necessary(p_lat_min(), min_value, false)) {
        polygon_lat.intersect_halfspace(-1, 0, -min_value);
    }
}

void BaseSet::clamp_p_lat_max(double max_value) {
    if (_is_halfspace_intersection_necessary(p_lat_max(), max_value, true)) {
        polygon_lat.intersect_halfspace(1, 0, max_value);
    }
}

void BaseSet::clamp_v_lat_min(double min_value) {
    if (_is_halfspace_intersection_necessary(v_lat_min(), min_value, false)) {
        polygon_lat.intersect_halfspace(0, -1, -min_value);
    }
}

void BaseSet::clamp_v_lat_max(double max_value) {
    if (_is_halfspace_intersection_necessary(v_lat_max(), max_value, true)) {
        polygon_lat.intersect_halfspace(0, 1, max_value);
    }
}

void BaseSet::clamp_to_inside_of_box(bg::model::box<bg::model::d2::point_xy<double>> box) {
    clamp_p_lon_min(box.min_corner().x());
    clamp_p_lon_max(box.max_corner().x());
    clamp_p_lat_min(box.min_corner().y());
    clamp_p_lat_max(box.max_corner().y());
}

std::vector<BaseSet> BaseSet::clamp_to_outside_of_box(BaseSet base_set,
                                                      bg::model::box<bg::model::d2::point_xy<double>> box) {
    BaseSet base_set2 = base_set;
    BaseSet base_set3 = base_set;

    base_set.clamp_p_lon_max(box.min_corner().x());
    base_set2.clamp_p_lon_min(box.max_corner().x());

    // clamp in lon direction for no overlapping with base_bet and base_set2

    base_set3.clamp_p_lon_min(box.min_corner().x());
    base_set3.clamp_p_lon_max(box.max_corner().x());

    BaseSet base_set4 = base_set3;

    base_set3.clamp_p_lat_max(box.min_corner().y());
    base_set4.clamp_p_lat_min(box.max_corner().y());

    return {base_set, base_set2, base_set3, base_set4};
}

std::vector<BaseSet> BaseSet::clamp_to_inside_of_rectangles(const std::vector<Rectangle> &rects) {
    std::vector<BaseSet> base_sets;
    base_sets.reserve(rects.size());
    for (const auto &[x_min, y_min, x_max, y_max] : rects) {
        if (x_min == x_max || y_min == y_max) {
            continue; // skip empty rectangles
        }
        BaseSet base_set = *this;
        base_set.clamp_p_lon_max(x_max);
        base_set.clamp_p_lon_min(x_min);
        base_set.clamp_p_lat_max(y_max);
        base_set.clamp_p_lat_min(y_min);
        base_sets.emplace_back(base_set);
    }

    return base_sets;
}
