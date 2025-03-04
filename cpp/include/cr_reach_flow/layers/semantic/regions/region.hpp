#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"

#include <commonroad_cpp/geometry/types.h>
#include <commonroad_cpp/roadNetwork/lanelet/lanelet.h>

#include <unordered_map>

namespace reach_flow::layers::semantic::regions {
class Region {
  private:
    const std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets;
    const sets::Rectangle bounding_box;
    const polygon_type polygon;

  public:
    /**
     * Create a new region with the given lanelet ids and polygon.
     *
     * @param lanelets The lanelets the region intersects with.
     * @param polygon The spatial occupancy of the region.
     */
    Region(std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets, polygon_type polygon);

    /**
     * Get the lanelets the region intersects with.
     *
     * @return The lanelets the region intersects with.
     */
    const std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> &get_lanelets() const { return lanelets; }

    /**
     * Get IDs of the lanelets the region intersects with.
     *
     * @return The IDs of the lanelets the region intersects with.
     */
    std::unordered_set<std::size_t> get_lanelet_ids() const;

    /**
     * Get the spatial occupancy of the region.
     *
     * @return Polygon representing the spatial occupancy of the region.
     */
    const polygon_type &get_polygon() const { return polygon; }

    /**
     * Get the bounding box of the region.
     *
     * @return Rectangle representing the bounding box of the region.
     */
    const sets::Rectangle &get_bounding_box() const { return bounding_box; }
};
} // namespace reach_flow::layers::semantic::regions
