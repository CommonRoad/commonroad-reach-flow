#include "cr_reach_flow/sets/base_set.hpp"

using namespace reach_flow::sets;

BaseSet::BaseSet(std::shared_ptr<Polygon> polygon_lon, std::shared_ptr<Polygon> polygon_lat)
    : polygon_lon(std::move(polygon_lon)), polygon_lat(std::move(polygon_lat)) {}

std::tuple<double, double, double, double> BaseSet::position_rectangle() const {
    return {p_lon_min(), p_lat_min(), p_lon_max(), p_lat_max()};
}

void BaseSet::clamp_p_lon_min(double min_value) {
    if (_is_halfspace_intersection_necessary(p_lon_min(), min_value, false)) {
        polygon_lon->intersect_halfspace(-1, 0, -min_value);
    }
}

void BaseSet::clamp_p_lon_max(double max_value) {
    if (_is_halfspace_intersection_necessary(p_lon_max(), max_value, true)) {
        polygon_lon->intersect_halfspace(1, 0, max_value);
    }
}

void BaseSet::clamp_v_lon_min(double min_value) {
    if (_is_halfspace_intersection_necessary(v_lon_min(), min_value, false)) {
        polygon_lon->intersect_halfspace(0, -1, -min_value);
    }
}

void BaseSet::clamp_v_lon_max(double max_value) {
    if (_is_halfspace_intersection_necessary(v_lon_max(), max_value, true)) {
        polygon_lon->intersect_halfspace(0, 1, max_value);
    }
}

void BaseSet::clamp_p_lat_min(double min_value) {
    if (_is_halfspace_intersection_necessary(p_lat_min(), min_value, false)) {
        polygon_lat->intersect_halfspace(-1, 0, -min_value);
    }
}

void BaseSet::clamp_p_lat_max(double max_value) {
    if (_is_halfspace_intersection_necessary(p_lat_max(), max_value, true)) {
        polygon_lat->intersect_halfspace(1, 0, max_value);
    }
}

void BaseSet::clamp_v_lat_min(double min_value) {
    if (_is_halfspace_intersection_necessary(v_lat_min(), min_value, false)) {
        polygon_lat->intersect_halfspace(0, -1, -min_value);
    }
}

void BaseSet::clamp_v_lat_max(double max_value) {
    if (_is_halfspace_intersection_necessary(v_lat_max(), max_value, true)) {
        polygon_lat->intersect_halfspace(0, 1, max_value);
    }
}
