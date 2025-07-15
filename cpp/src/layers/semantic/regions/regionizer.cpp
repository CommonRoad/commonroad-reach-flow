#include "cr_reach_flow/layers/semantic/regions/regionizer.hpp"

#include "commonroad_cpp/roadNetwork/lanelet/lanelet.h"
#include "commonroad_cpp/roadNetwork/road_network.h"

#include <ranges>

using namespace reach_flow::layers::semantic::regions;

namespace bg = boost::geometry;

using reach_flow::sets::BaseSet;

Regionizer::Regionizer(const std::shared_ptr<World> &world,
                       const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, double inflation_radius,
                       double minimal_area, const std::unordered_set<size_t> &route_lanelet_ids)
    : regions(initialize(world, ego_ccs, inflation_radius, minimal_area, route_lanelet_ids)) {}

std::vector<std::shared_ptr<Region>>
Regionizer::initialize(const std::shared_ptr<World> &world,
                       const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs, double inflation_radius,
                       double minimal_area, const std::unordered_set<size_t> &route_lanelet_ids) {
    auto lanelet_polygons = get_relevant_lanelets(world, route_lanelet_ids);
    // Inflate according to ego shape
    auto inflated_lanelet_polygons =
        lanelet_polygons | std::views::transform([&inflation_radius](const auto &lanelet_polygon) {
            return LaneletPolygon{lanelet_polygon.lanelet_id,
                                  inflate_polygon(lanelet_polygon.polygon, inflation_radius)};
        });
    // Remove polygons that are not convertible to the ego CCS
    auto convertible_polygons = inflated_lanelet_polygons | std::views::filter([&](const auto &lanelet_polygon) {
                                    // check if any vertex is in the projection domain of the ego CCS
                                    const auto &vertices = lanelet_polygon.polygon.outer();
                                    return std::any_of(vertices.begin(), vertices.end(), [&](const auto &vertex) {
                                        return ego_ccs->cartesianPointInProjectionDomain(vertex.x(), vertex.y());
                                    });
                                });
    // Convert to ego CCS
    auto ccs_polygons_ =
        convertible_polygons | std::views::transform([&](const auto &lanelet_polygon) {
            return LaneletPolygon{lanelet_polygon.lanelet_id, convert_to_ccs(lanelet_polygon.polygon, ego_ccs)};
        });
    std::vector<LaneletPolygon> ccs_polygons{ccs_polygons_.begin(), ccs_polygons_.end()};

    // Compute clusters of intersecting polygons
    auto clusters = cluster_polygons(ccs_polygons);

    // Create multi_regions for each cluster
    std::unordered_map<std::set<size_t>, bg::model::multi_polygon<polygon_type>, boost::hash<std::set<size_t>>>
        multi_regions;
    for (auto &lanelet_polygon : ccs_polygons) {
        multi_regions[{lanelet_polygon.lanelet_id}].emplace_back(std::move(lanelet_polygon.polygon));
    }
    for (const auto &cluster : clusters) {
        create_multi_regions_from_cluster(cluster, minimal_area, multi_regions);
    }

    // Create regions by separating multi polygon into single polygons
    std::vector<std::shared_ptr<Region>> regions;
    regions.reserve(multi_regions.size());
    for (auto &region : multi_regions) {
        auto lanelets_ =
            world->getRoadNetwork()->getLaneletNetwork() |
            std::views::filter([&region](const auto &lanelet) { return region.first.contains(lanelet->getId()); }) |
            std::views::transform([](const auto &lanelet) { return std::make_pair(lanelet->getId(), lanelet); });
        std::unordered_map<size_t, std::shared_ptr<Lanelet>> lanelets{lanelets_.begin(), lanelets_.end()};
        for (auto &polygon : region.second) {
            regions.emplace_back(std::make_shared<Region>(lanelets, std::move(polygon)));
        }
    }
    return regions;
}

std::vector<Regionizer::LaneletPolygon>
Regionizer::get_relevant_lanelets(const std::shared_ptr<World> &world,
                                  const std::unordered_set<size_t> &route_lanelet_ids) {
    if (route_lanelet_ids.empty()) {
        auto lanelet_polygons =
            world->getRoadNetwork()->getLaneletNetwork() | std::views::transform([](const auto &lanelet) {
                return LaneletPolygon{lanelet->getId(), lanelet->getOuterPolygon()};
            });
        return {lanelet_polygons.begin(), lanelet_polygons.end()};
    }
    auto route_lanelets = world->getRoadNetwork()->getLaneletNetwork() | std::views::filter([&](const auto &lanelet) {
                              return route_lanelet_ids.contains(lanelet->getId());
                          });

    // Add all lanelets that are adjacent to route lanelets
    std::unordered_map<size_t, std::shared_ptr<Lanelet>> relevant_lanelets{};
    std::vector<std::shared_ptr<Lanelet>> new_lanelets{route_lanelets.begin(), route_lanelets.end()};
    while (!new_lanelets.empty()) {
        for (const auto &lanelet : new_lanelets) {
            relevant_lanelets[lanelet->getId()] = lanelet;
        }
        std::vector<std::shared_ptr<Lanelet>> adjacent_lanelets;
        for (const auto &lanelet : new_lanelets) {
            auto left_adj = lanelet->getAdjacentLeft().adj;
            auto right_adj = lanelet->getAdjacentRight().adj;
            if (left_adj != nullptr && !relevant_lanelets.contains(left_adj->getId())) {
                adjacent_lanelets.emplace_back(left_adj);
            }
            if (right_adj != nullptr && !relevant_lanelets.contains(right_adj->getId())) {
                adjacent_lanelets.emplace_back(right_adj);
            }
        }
        new_lanelets = std::move(adjacent_lanelets);
    }

    auto lanelet_polygons = relevant_lanelets | std::views::transform([](const auto &pair) {
                                return LaneletPolygon{pair.first, pair.second->getOuterPolygon()};
                            });
    return {lanelet_polygons.begin(), lanelet_polygons.end()};
}

// TODO: Currently this simply enlarges the polygon by the same amount in all directions
// to get more accurate results, we should distinguish between length and width of the ego vehicle
// to do so, we could try adding the shape of the ego vehicle in the CCS using Minkowski sum
polygon_type Regionizer::inflate_polygon(const polygon_type &polygon, const double inflation_radius) {
    const bg::strategy::buffer::distance_symmetric distance_strategy(inflation_radius);
    const bg::strategy::buffer::join_miter join_strategy{};
    constexpr bg::strategy::buffer::end_flat end_strategy{};
    constexpr bg::strategy::buffer::point_square point_strategy{};
    constexpr bg::strategy::buffer::side_straight side_strategy{};

    bg::model::multi_polygon<polygon_type> multi_polygon_output;

    // compute buffered polygon
    bg::buffer(polygon, multi_polygon_output, distance_strategy, side_strategy, join_strategy, end_strategy,
               point_strategy);

    if (multi_polygon_output.size() != 1) {
        throw std::logic_error("Buffering convex polygon created more/less than one output.");
    }

    return multi_polygon_output[0];
}

polygon_type Regionizer::convert_to_ccs(const polygon_type &polygon,
                                        const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ccs) {
    geometry::EigenPolyline outer_polyline;
    for (const auto &vertex : polygon.outer()) {
        if (ccs->cartesianPointInProjectionDomain(vertex.x(), vertex.y())) {
            outer_polyline.emplace_back(vertex.x(), vertex.y());
        }
    }
    auto ccs_polyline = ccs->convertListOfPointsToCurvilinearCoords(outer_polyline, 4);
    polygon_type ccs_polygon;
    ccs_polygon.outer().reserve(ccs_polyline.size());
    for (const auto &point : ccs_polyline) {
        ccs_polygon.outer().emplace_back(point.x(), point.y());
    }
    return ccs_polygon;
}

std::vector<std::unordered_set<size_t>>
Regionizer::cluster_polygons(const std::vector<Regionizer::LaneletPolygon> &polygons) {
    std::vector<std::unordered_set<size_t>> clusters;
    clusters.resize(polygons.size());
    std::unordered_map<size_t, size_t> lanelet_to_cluster_idx;
    for (size_t i = 0; i < polygons.size(); ++i) {
        const auto &lanelet_id = polygons[i].lanelet_id;
        lanelet_to_cluster_idx[lanelet_id] = i;
        clusters[i].insert(lanelet_id);
    }

    // Check for intersections
    // If intersection is found, merge clusters and remove one by pointing to the other
    for (const auto &polygon_1 : polygons) {
        for (const auto &polygon_2 : polygons) {
            auto cluster_idx_1 = lanelet_to_cluster_idx[polygon_1.lanelet_id];
            auto cluster_idx_2 = lanelet_to_cluster_idx[polygon_2.lanelet_id];
            // Skip a pair if we already checked the symmetric pair or the pair already belongs to the same cluster
            if (polygon_1.lanelet_id >= polygon_2.lanelet_id || cluster_idx_1 == cluster_idx_2) {
                continue;
            }
            // If the polygons intersect, merge the clusters
            if (bg::intersects(polygon_1.polygon, polygon_2.polygon)) {
                // We need to reroute everything from cluster 2 to cluster 1 so that we only have direct links
                for (const auto &lanelet_id : clusters[cluster_idx_2]) {
                    lanelet_to_cluster_idx[lanelet_id] = cluster_idx_1;
                }
                clusters[cluster_idx_1].merge(clusters[cluster_idx_2]);
            }
        }
    }

    // Extract all active clusters (i.e., pointed to at least once by lanelet_to_cluster_idx) as our result
    auto vals = std::views::values(lanelet_to_cluster_idx);
    auto active_cluster_idxs = std::unordered_set<size_t>{vals.begin(), vals.end()};
    std::vector<std::unordered_set<size_t>> active_clusters;
    active_clusters.reserve(active_cluster_idxs.size());
    for (const auto &idx : active_cluster_idxs) {
        active_clusters.emplace_back(std::move(clusters[idx]));
    }
    return active_clusters;
}

namespace {
/**
 * Generate the immediate supersets of a given set.
 *
 * @param cur_set The current set
 * @param full_set The full set of which we want to generate the power set
 * @param max_idx The maximum index into the full set of elements in cur_set
 * @param supersets Output vector of pairs of supersets and the maximum index of the last element added to the superset
 */
void generate_supersets(const std::set<size_t> &cur_set, const std::vector<size_t> &full_set,
                        std::optional<size_t> max_idx,
                        std::vector<std::pair<std::set<size_t>, std::optional<size_t>>> &supersets) {
    const size_t max_idx_value = max_idx.has_value() ? *max_idx + 1 : 0;
    for (size_t i = max_idx_value; i < full_set.size(); ++i) {
        auto next = cur_set;
        next.insert(full_set[i]);
        supersets.emplace_back(next, i);
    }
}

/**
 * Iterate over the power set of a given set. The subsets are generated with increasing cardinality.
 *
 * @param full_set The set of elements for which to generate the power set
 * @param func The function to apply to each subset. If the function returns false, the subset is not further processed.
 */
template <typename Func> void iterate_powerset(const std::vector<size_t> &full_set, Func func) {
    std::vector<std::pair<std::set<size_t>, std::optional<size_t>>> subsets{{{}, std::nullopt}};
    // In every iteration, the cardinality of the subsets increases by one
    while (!subsets.empty()) {
        std::vector<std::pair<std::set<size_t>, std::optional<size_t>>> new_subsets;
        for (const auto &[subset, max_idx] : subsets) {
            // Apply the function to the subset and only generate supersets if the function returns true
            if (func(subset)) {
                generate_supersets(subset, full_set, max_idx, new_subsets);
            }
        }
        subsets = std::move(new_subsets);
    }
}

/**
 * Generate the immediate subsets of a given set.
 * An immediate subset is a subset with exactly one fewer element.
 *
 * @param set The set for which to generate the immediate subsets
 * @return A range of immediate subsets
 */
auto immediate_subsets(const std::set<size_t> &set) {
    return set | std::views::transform([&](const auto &elem) {
               auto immediate_subset = set;
               immediate_subset.erase(elem);
               return immediate_subset;
           });
}

/**
 * Check whether the given geometry is almost empty.
 *
 * @tparam Geometry boost::geometry geometry type
 * @param geometry The geometry to check
 * @param minimal_area The minimal area
 * @return Whether the area of the given geometry is smaller than the given minimal area
 */
template <typename Geometry> bool is_almost_empty(const Geometry &geometry, double minimal_area) {
    return bg::is_empty(geometry) || bg::area(geometry) < minimal_area;
}
} // namespace

void Regionizer::create_multi_regions_from_cluster(
    const std::unordered_set<size_t> &cluster, double minimal_area,
    std::unordered_map<std::set<size_t>, bg::model::multi_polygon<polygon_type>, boost::hash<std::set<size_t>>>
        &multi_regions) {
    std::vector<size_t> cluster_vec{cluster.begin(), cluster.end()};
    iterate_powerset(cluster_vec, [&](const auto &subset) {
        // Skip all subsets with less than 2 elements, since we already processed them
        if (subset.size() < 2) {
            return true;
        }

        // Generate all immediate subsets (i.e., subsets with exactly one fewer element)
        auto immediate_subsets_ = immediate_subsets(subset);
        std::vector<std::set<size_t>> immediate_subsets{immediate_subsets_.begin(), immediate_subsets_.end()};

        // If the region for any immediate subset is empty, this region is automatically empty
        if (std::ranges::any_of(immediate_subsets, [&multi_regions](const auto &immediate_subset) {
                return !multi_regions.contains(immediate_subset);
            })) {
            return false;
        }

        // Compute the intersection of any two immediate subsets (they are guaranteed to cover the whole subset)
        // Also there are at least two, since the cardinality of subset is at least 2
        bg::model::multi_polygon<polygon_type> intersection;
        bg::intersection(multi_regions[immediate_subsets[0]], multi_regions[immediate_subsets[1]], intersection);

        // If the intersection is empty, we do not need to generate sets containing this subset
        if (is_almost_empty(intersection, minimal_area)) {
            return false;
        }

        // Set the region for the current subset to the intersection
        multi_regions[subset] = std::move(intersection);
        return true;
    });
    iterate_powerset(cluster_vec, [&](const auto &subset) {
        // Skip all subsets with less than 2 elements
        if (subset.size() < 2) {
            return true;
        }
        // Empty intersection, so we do not need to look further
        if (!multi_regions.contains(subset)) {
            return false;
        }
        // Remove the intersection from all immediate subsets
        const auto &intersection = multi_regions[subset];
        for (const auto &immediate_subset : immediate_subsets(subset)) {
            bg::model::multi_polygon<polygon_type> difference;
            bg::difference(multi_regions[immediate_subset], intersection, difference);
            if (is_almost_empty(difference, minimal_area)) {
                multi_regions.erase(immediate_subset);
            } else {
                multi_regions[immediate_subset] = std::move(difference);
            }
        }
        return true;
    });
}

std::vector<std::pair<BaseSet, std::shared_ptr<Region>>> Regionizer::regionize(const BaseSet &base_set) const {
    const auto &position_rectangle = base_set.position_rectangle();
    const box_type position_box{.ll = {position_rectangle.x_min, position_rectangle.y_min},
                                .ur = {position_rectangle.x_max, position_rectangle.y_max}};

    std::vector<std::pair<BaseSet, std::shared_ptr<Region>>> split_sets{};
    // iterate through region and examine propagated sets that are intersecting with the region
    for (auto const &region : regions) {
        // first compute intersection with bounding box
        // --> exact intersection is more expensive, so we only want to compute it if necessary
        // there is no possibility of intersection
        if (!position_rectangle.intersects(region->get_bounding_box())) {
            continue;
        }

        // there is a possibility of intersection, so compute it
        bg::model::multi_polygon<polygon_type> polygon_intersected;
        bg::intersection(region->get_polygon(), position_box, polygon_intersected);

        if (bg::is_empty(polygon_intersected)) {
            continue;
        }

        // copy the base set
        auto restricted_base_set = base_set;
        // intersect the reachable set with the polygon
        // as we can only represent axis-aligned rectangles in the position domain,
        // we have to overapproximate by using the polygon bounds
        auto [p_lon_min, p_lat_min, p_lon_max, p_lat_max] = bg::return_envelope<sets::Rectangle>(polygon_intersected);
        restricted_base_set.clamp_p_lon_min(p_lon_min);
        restricted_base_set.clamp_p_lat_min(p_lat_min);
        restricted_base_set.clamp_p_lon_max(p_lon_max);
        restricted_base_set.clamp_p_lat_max(p_lat_max);
        split_sets.emplace_back(restricted_base_set, region);
    }

    return split_sets;
}
