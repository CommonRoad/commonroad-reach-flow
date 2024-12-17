#include "cr_reach_flow/layers/semantic/regions/region.hpp"

#include <ranges>

using namespace reach_flow::layers::semantic::regions;

namespace bg = boost::geometry;

Region::Region(std::unordered_map<std::size_t, std::shared_ptr<Lanelet>> lanelets, polygon_type polygon)
    : lanelets(std::move(lanelets)), bounding_box(bg::return_envelope<sets::Rectangle>(polygon)),
      polygon(std::move(polygon)) {}

std::unordered_set<std::size_t> Region::get_lanelet_ids() const {
    auto lanelet_ids = lanelets | std::views::keys;
    return std::unordered_set<size_t>{lanelet_ids.begin(), lanelet_ids.end()};
}
