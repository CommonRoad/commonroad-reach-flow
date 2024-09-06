#pragma once

#include "cr_reach_flow/sets/polygon.hpp"
#include "cr_reach_flow/sets/vertex.hpp"

#include <commonroad_cpp/geometry/types.h>
#include <commonroad_cpp/roadNetwork/lanelet/lanelet.h>

#include <ranges>
#include <unordered_map>
#include <utility>

namespace reach_flow::layers::semantic::regions {
class Region {
  private:
    std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets;
    reach_flow::sets::Polygon polygon;

  public:
    /**
     * Create a new region with the given lanelet ids and polygon.
     *
     * @param lanelets The lanelets the region intersects with.
     * @param polygon The spatial occupancy of the region.
     */
    Region(std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets, reach_flow::sets::Polygon polygon)
        : lanelets(std::move(lanelets)), polygon(std::move(polygon)) {}

    /**
     * Create a new region with the given lanelet ids and polygon.
     *
     * @param lanelets The lanelets the region intersects with.
     * @param polygon The spatial occupancy of the region as boost::geometry polygon.
     */
    Region(std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets, const polygon_type &polygon);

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
    const reach_flow::sets::Polygon &get_polygon() const { return polygon; }
};
} // namespace reach_flow::layers::semantic::regions
