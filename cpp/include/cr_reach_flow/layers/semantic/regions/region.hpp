#pragma once

#include "cr_reach_flow/sets/vertex.hpp"

#include <commonroad_cpp/geometry/types.h>

#include <ranges>
#include <set>
#include <utility>

namespace reach_flow::layers::semantic::regions {
class Region {
  private:
    std::set<std::size_t> lanelet_ids;
    polygon_type polygon;

  public:
    Region(std::set<std::size_t> lanelet_ids, polygon_type polygon)
        : lanelet_ids(std::move(lanelet_ids)), polygon(std::move(polygon)) {}

    const std::set<std::size_t> &get_lanelet_ids() const { return lanelet_ids; }
    const polygon_type &get_polygon() const { return polygon; }

    std::vector<reach_flow::sets::Vertex> vertices() const;
};
} // namespace reach_flow::layers::semantic::regions
