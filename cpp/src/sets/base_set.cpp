#include "cr_reach_flow/sets/base_set.hpp"

#include <ranges>

using namespace reach_flow::sets;

BaseSet::BaseSet(Polygon polygon_lon, Polygon polygon_lat)
    : polygon_lon(std::move(polygon_lon)), polygon_lat(std::move(polygon_lat)) {}

Rectangle BaseSet::position_rectangle() const {
    return {.x_min = p_lon_min(), .y_min = p_lat_min(), .x_max = p_lon_max(), .y_max = p_lat_max()};
}

BaseSet BaseSet::convex_union(std::vector<BaseSet> sets) {
    if (sets.empty()) {
        return {};
    }

    std::vector<Polygon> lon_polygons;
    lon_polygons.reserve(sets.size());
    std::ranges::move(sets | std::views::transform([](const BaseSet &set) { return set.polygon_lon; }),
                      std::back_inserter(lon_polygons));

    std::vector<Polygon> lat_polygons;
    lat_polygons.reserve(sets.size());
    std::ranges::move(sets | std::views::transform([](const BaseSet &set) { return set.polygon_lat; }),
                      std::back_inserter(lat_polygons));

    return {Polygon::convex_union(lon_polygons), Polygon::convex_union(lat_polygons)};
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

bool BaseSet::approx_equal(const BaseSet &other, double epsilon) const {
    return polygon_lon.approx_equal(other.polygon_lon, epsilon) && polygon_lat.approx_equal(other.polygon_lat);
}
