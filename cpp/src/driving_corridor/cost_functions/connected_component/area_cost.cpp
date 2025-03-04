#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/area_cost.hpp"

#include "cr_reach_flow/layers/repartition/helper/sweep_line.hpp"

#include <numeric>

using namespace reach_flow::driving_corridor::cost_functions::connected_component;

double AreaCostBase::compute_area(const std::vector<sets::Rectangle> &rectangles) const {
    const auto &repartitioned =
        overlap_free ? rectangles : layers::repartition::helper::SweepLine::repartition_rectangles(rectangles);
    return std::transform_reduce(repartitioned.begin(), repartitioned.end(), 0.0, std::plus{},
                                 [](const sets::Rectangle &rectangle) { return rectangle.area(); });
}
