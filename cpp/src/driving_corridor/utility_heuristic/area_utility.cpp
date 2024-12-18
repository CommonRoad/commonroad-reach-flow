#include "cr_reach_flow/driving_corridor/utility_heuristic/reach_node/area_utility.hpp"

using namespace reach_flow::driving_corridor::utility_heuristic::reach_node;

double AreaUtilityBase::compute_area(const sets::BaseSet &base_set) { return base_set.position_rectangle().area(); }
