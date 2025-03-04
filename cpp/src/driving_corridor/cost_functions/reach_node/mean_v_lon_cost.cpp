#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/mean_v_lon_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::reach_node;

double MeanVLonCostBase::compute_mean_v_lon(const sets::BaseSet &base_set) {
    return (base_set.v_lon_max() - base_set.v_lon_min()) / 2;
}
