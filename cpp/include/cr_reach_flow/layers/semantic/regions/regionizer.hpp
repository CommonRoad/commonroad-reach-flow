#pragma once

#include "cr_reach_flow/layers/semantic/regions/region.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <commonroad_cpp/geometry/types.h>
#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

#include <unordered_set>

namespace reach_flow::layers::semantic::regions {
class Regionizer {
  private:
    const std::vector<std::shared_ptr<Region>> regions;

    struct LaneletPolygon {
        std::size_t lanelet_id;
        polygon_type polygon;
    };

    /**
     * Initialize the regions of the regionizer.
     *
     * @param world The world of the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param inflation_radius The radius by which to inflate the lanelets to consider the vehicle shape.
     * @param minimal_area The minimal area of a region to be considered.
     * @param route_lanelet_ids The lanelet IDs of the route.
     * @return A vector of regions.
     */
    static std::vector<std::shared_ptr<Region>>
    initialize(const std::shared_ptr<World> &world,
               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, double inflation_radius,
               double minimal_area, const std::unordered_set<size_t> &route_lanelet_ids);

    static std::vector<LaneletPolygon> get_relevant_lanelets(const std::shared_ptr<World> &world,
                                                             const std::unordered_set<size_t> &route_lanelet_ids);

    /**
     * Enlarge a polygon by a given margin.
     *
     * @param polygon The polygon to enlarge.
     * @param inflation_radius The margin by which to enlarge the polygon.
     * @return The enlarged polygon.
     */
    static polygon_type inflate_polygon(const polygon_type &polygon, double inflation_radius);

    /**
     * Convert a polygon to the given curvilinear coordinate system, filtering out points that are not in the projection
     * domain.
     *
     * @param polygon Polygon to convert (at least one vertex must be in the projection domain).
     * @param ccs The curvilinear coordinate system.
     * @return The converted polygon.
     */
    static polygon_type convert_to_ccs(const polygon_type &polygon,
                                       const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs);

    /**
     * Cluster a vector of polygons into intersecting groups.
     *
     * @param polygons A vector of polygons with associated lanelet IDs.
     * @return A vector of index sets, each representing a cluster of intersecting polygons.
     */
    static std::vector<std::unordered_set<size_t>> cluster_polygons(const std::vector<LaneletPolygon> &polygons);

    /**
     * Create regions represented by multi polygons from a cluster of lanelet IDs.
     *
     * @param cluster A cluster of lanelet IDs.
     * @param minimal_area The minimal area of a region to be considered.
     * @param multi_regions Map to store the multi polygons representing the regions.
     *      Should be initialized with regions for single lanelets.
     */
    static void create_multi_regions_from_cluster(
        const std::unordered_set<size_t> &cluster, double minimal_area,
        std::unordered_map<std::set<size_t>, boost::geometry::model::multi_polygon<polygon_type>,
                           boost::hash<std::set<size_t>>> &multi_regions);

  public:
    /**
     * Create a regionizer for the given world and curvilinear coordinate system.
     *
     * @param world The world of the scenario.
     * @param ego_ccs The curvilinear coordinate system of the ego vehicle.
     * @param inflation_radius The radius by which to inflate the lanelets to consider the vehicle shape.
     * @param minimal_area The minimal area of a region to be considered.
     * @param route_lanelet_ids The lanelet IDs of the route.
     */
    Regionizer(const std::shared_ptr<World> &world,
               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, double inflation_radius = 0.8,
               double minimal_area = 0.01, const std::unordered_set<size_t> &route_lanelet_ids = {});

    /**
     * Get the lanelet regions.
     *
     * @return A vector of regions.
     */
    const std::vector<std::shared_ptr<Region>> &get_regions() const { return regions; }

    /**
     * Split the base set so that each resulting base set only occupies one region.
     *
     * @param base_set The base set to split.
     * @return A vector of base sets split to the regions.
     */
    std::vector<std::pair<reach_flow::sets::BaseSet, std::shared_ptr<Region>>>
    regionize(const reach_flow::sets::BaseSet &base_set) const;
};
} // namespace reach_flow::layers::semantic::regions
