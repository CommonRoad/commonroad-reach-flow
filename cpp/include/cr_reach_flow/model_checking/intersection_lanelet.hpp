#pragma once

#include "cr_reach_flow/layers/semantic/regions/region.hpp"
#include <commonroad_cpp/roadNetwork/lanelet/lanelet.h>
#include <commonroad_cpp/world.h>

#include <memory>
#include <vector>

namespace reach_flow::model_checking::intersection_lanelet {

/**
 * Creates vector of lanelets that are only of type intersection given a vector of lanelets

 * @param lanelet_vector Vector of lanelets where only lanelets of type intersection get returned
 * @return The vector of lanelets
 */
std::vector<std::shared_ptr<Lanelet>>
get_intersection_lanelets(const std::vector<std::shared_ptr<Lanelet>> &lanelet_vector);

/**
 * Creates vector of lanelets with type intersection the obstacle vehicle occupies

 * @param obstacle_id ID of the other vehicle that ego vehicle is in the intersection of
 * @param world World
 * @param step Timestep
 * @return The vector of lanelets
 */
std::vector<std::shared_ptr<Lanelet>>
get_obstacle_lanelets_type_intersection_from_ref_path(size_t obstacle_id, const std::shared_ptr<World> &world,
                                                      int step);

/**
 * Creates vector of lanelets with type intersection the ego vehicle occupies

 * @param region Region
 * @return The vector of lanelets
 */
std::vector<std::shared_ptr<Lanelet>>
get_ego_lanelets_type_intersection(const std::shared_ptr<layers::semantic::regions::Region> &region);

/**
 * Creates a multi_polygon of all the intersections of the lanelets
 *
 * @param ego_lanelets Vector of lanelets the ego vehicle occupies
 * @param obst_lanelets Vector of lanelet the obstacle vehicle occupies
 * @return The multi_polygon
 */
multi_polygon_type get_conflict_area_lanelets_as_polygon(const std::vector<std::shared_ptr<Lanelet>> &ego_lanelets,
                                                         const std::vector<std::shared_ptr<Lanelet>> &obst_lanelets);

/**
 * Converts a rectangle into a poylgon
 *
 * @param rect Rectangle that gets converted into a polygon
 * @return The polygon
 */
polygon_type convert_rectangle_to_polygon(const sets::Rectangle &rect);

/**
 * Get the turning direction from route lanelets
 *
 * @param lanelets lanelets of the route the vehicle takes
 * @return The turning directions
 */
std::unordered_set<Direction> get_turning_directions(std::vector<std::shared_ptr<Lanelet>> lanelets);
} // namespace reach_flow::model_checking::intersection_lanelet
