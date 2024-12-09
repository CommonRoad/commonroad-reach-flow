#include "cr_reach_flow/driving_corridor/utility_heuristic/area_utility.hpp"

using namespace reach_flow::driving_corridor::utility_heuristic;

double AreaUtilityBase::compute_area(const reach_flow::sets::BaseSet &base_set) {
    return base_set.position_rectangle().area();
}
