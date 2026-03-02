#include "cr_reach_flow/model_checking/intersection_lanelet.hpp"

#include "cr_reach_flow/layers/semantic/regions/region.hpp"
#include "cr_reach_flow/sets/conversion.hpp"
#include <boost/geometry.hpp>
#include <commonroad_cpp/obstacle/obstacle.h>
#include <commonroad_cpp/roadNetwork/lanelet/lane.h>
#include <commonroad_cpp/world.h>
#include <ranges>

#include <boost/geometry/algorithms/intersection.hpp>

namespace bg = boost::geometry;

using geometry::CurvilinearCoordinateSystem;

namespace reach_flow::model_checking::intersection_lanelet {

std::vector<std::shared_ptr<Lanelet>>
get_intersection_lanelets(const std::vector<std::shared_ptr<Lanelet>> &lanelet_vector) {

    std::vector<std::shared_ptr<Lanelet>> intersection_lanelets;

    for (const auto &lanelets : lanelet_vector) {
        if (lanelets->hasLaneletType(LaneletType::intersection)) {
            intersection_lanelets.push_back(lanelets);
        }
    }

    return intersection_lanelets;
}

std::vector<std::shared_ptr<Lanelet>>
get_obstacle_lanelets_type_intersection_from_ref_path(size_t obstacle_id, const std::shared_ptr<World> &world,
                                                      int step) {

    auto obstacle = world->findObstacle(obstacle_id);
    auto obstacle_lanelets = obstacle->getReferenceLane(world->getRoadNetwork(), step)->getContainedLanelets();

    return get_intersection_lanelets(obstacle_lanelets);
}

std::vector<std::shared_ptr<Lanelet>>
get_ego_lanelets_type_intersection(const std::shared_ptr<reach_flow::layers::semantic::regions::Region> &region) {

    auto ego_lanelets = region->get_lanelets();
    std::vector<std::shared_ptr<Lanelet>> ego_lanelets_as_vector;
    for (const auto &val : ego_lanelets | std::views::values) {
        ego_lanelets_as_vector.push_back(val);
    }

    return get_intersection_lanelets(ego_lanelets_as_vector);
}

multi_polygon_type get_conflict_area_lanelets_as_polygon(const std::vector<std::shared_ptr<Lanelet>> &obstacle_one,
                                                         const std::vector<std::shared_ptr<Lanelet>> &obstacle_two) {

    multi_polygon_type conflict_area_multi;
    for (const auto &obstacle_lanelet_two : obstacle_two) {
        for (const auto &obstacle_lanelet_one : obstacle_one) {
            multi_polygon_type intersection_area;
            bg::intersection(obstacle_lanelet_two->getOuterPolygon(), obstacle_lanelet_one->getOuterPolygon(),
                             intersection_area);
            multi_polygon_type tmp;
            bg::union_(conflict_area_multi, intersection_area, tmp);
            conflict_area_multi = std::move(tmp);
        }
    }
    return conflict_area_multi;
}

polygon_type convert_rectangle_to_polygon(const sets::Rectangle &rect) {
    polygon_type poly;

    poly.outer().resize(5);

    poly.outer()[0] = point_type(rect.x_min, rect.y_min);
    poly.outer()[1] = point_type(rect.x_max, rect.y_min);
    poly.outer()[2] = point_type(rect.x_max, rect.y_max);
    poly.outer()[3] = point_type(rect.x_min, rect.y_max);
    poly.outer()[4] = poly.outer()[0];

    return poly;
}

std::unordered_set<Direction> get_turning_directions(std::vector<std::shared_ptr<Lanelet>> lanelets) {

    // State tracks:
    // Mode: 0 = Before incoming, 1 = On incoming, 2 = In intersection, 3 = Done
    std::tuple<int, bool, bool, bool> state = {0, true, true, true};
    auto &[mode, left, straight, right] = state;

    // An obstacle turns (left/straight/right) if it leaves an incoming at some point
    // and then stays on (left/straight/right) lanelets until it leaves the intersection (the until here is weak)

    for (const auto &lets : lanelets) {
        if (mode == 3) {
            break;
        }

        auto on_incoming = lets->hasLaneletType(LaneletType::incoming);
        auto on_intersection = lets->hasLaneletType(LaneletType::intersection);

        switch (mode) {
        case 0:
            // Before incoming
            if (on_incoming) {
                mode = 1;
            }
            break;

        case 1:
            // on incoming
            if (on_incoming) {
                // We stay before the intersection
                break;
            }
            // We have left the incoming and entered the intersection
            mode = 2;
            // Intentional fall-through to the next case
            // we have to check on what kind of direction lanelet the obstacle is at this step
            [[fallthrough]];

        case 2:
            // In intersection
            if (!on_intersection) {
                // we are done
                mode = 3;
            } else {
                // If we leave a lanelet for a direction, that direction is no longer possible
                if (right && !lets->hasLaneletType(LaneletType::right)) {
                    right = false;
                }
                if (straight && !lets->hasLaneletType(LaneletType::straight)) {
                    straight = false;
                }
                if (left && !lets->hasLaneletType(LaneletType::left)) {
                    left = false;
                }
                if (!left && !straight && !right) {
                    // We are done
                    mode = 3;
                }
            }
            break;

        default:
            throw std::logic_error("Invalid mode in get_turning_directions");
        }
    }

    // We are done, directions that do not yet have a value are set to true, since we have a weak until
    std::unordered_set<Direction> directions;
    if (mode >= 2) {
        // In mode 0 or 1, we have not entered the intersection yet, so we did not fulfill the eventuality
        if (left) {
            directions.insert(Direction::left);
        }
        if (straight) {
            directions.insert(Direction::straight);
        }
        if (right) {
            directions.insert(Direction::right);
        }
    }

    return directions;
}
} // namespace reach_flow::model_checking::intersection_lanelet
