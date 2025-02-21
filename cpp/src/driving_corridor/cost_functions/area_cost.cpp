#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/area_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::reach_node;

double AreaCostBase::compute_area(const sets::BaseSet &base_set) { return base_set.position_rectangle().area(); }
