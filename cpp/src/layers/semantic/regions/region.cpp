#include "cr_reach_flow/layers/semantic/regions/region.hpp"

#include <ranges>

using namespace reach_flow::layers::semantic::regions;

using reach_flow::sets::Polygon;

Region::Region(std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets, const polygon_type &polygon)
    : lanelets(std::move(lanelets)), polygon(Polygon::from_env_model_polygon(polygon)) {}

std::unordered_set<std::size_t> Region::get_lanelet_ids() const {
    auto lanelet_ids = lanelets | std::views::keys;
    return std::unordered_set<size_t>{lanelet_ids.begin(), lanelet_ids.end()};
}
