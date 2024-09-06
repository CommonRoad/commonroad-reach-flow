#include "cr_reach_flow/layers/semantic/regions/region.hpp"

using namespace reach_flow::layers::semantic::regions;

using reach_flow::sets::Polygon;

Region::Region(std::set<std::size_t> lanelet_ids, const polygon_type &polygon)
    : lanelet_ids(std::move(lanelet_ids)), polygon(Polygon::from_boost_polygon(polygon)) {}
