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
    /**
     * Create a new region with the given lanelet ids and polygon.
     *
     * @param lanelet_ids The lanelet ids of the lanelets the region intersects with.
     * @param polygon The spatial occupancy of the region.
     */
    Region(std::set<std::size_t> lanelet_ids, polygon_type polygon)
        : lanelet_ids(std::move(lanelet_ids)), polygon(std::move(polygon)) {}

    /**
     * Get the lanelet ids of the lanelets the region intersects with.
     *
     * @return The lanelet ids of the lanelets the region intersects with.
     */
    const std::set<std::size_t> &get_lanelet_ids() const { return lanelet_ids; }

    /**
     * Get the spatial occupancy of the region.
     *
     * @return Polygon representing the spatial occupancy of the region.
     */
    const polygon_type &get_polygon() const { return polygon; }

    /**
     * Get the vertices of the region polygon.
     *
     * @return A vector of vertices.
     */
    std::vector<reach_flow::sets::Vertex> vertices() const;
};
} // namespace reach_flow::layers::semantic::regions
