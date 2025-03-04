#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/connected_component/connected_component_cost.hpp"
#include "cr_reach_flow/driving_corridor/cost_functions/reach_node/reach_node_cost.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_represented.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <cmath>

namespace reach_flow::driving_corridor::cost_functions::connected_component {

class AreaCostBase {
  private:
    const bool overlap_free;

  protected:
    explicit AreaCostBase(bool overlap_free = false) : overlap_free(overlap_free) {}

    /**
     * Compute the area of the union of the given rectangles.
     *
     * @param rectangles The rectangles.
     * @return The area of the union of the rectangles.
     */
    double compute_area(const std::vector<sets::Rectangle> &rectangles) const;
};

template <nodes::concepts::BaseSetRepresented T> class AreaCost : public ConnectedComponentCost<T, double>,
                                                                  private AreaCostBase {
  private:
    const double weight;

  public:
    /**
     * Construct a cost function based on the drivable area of the connected component.
     *
     * The cost is computed as $\exp(-w A)$ where $A$ is the drivable area of the connected component.
     * Note that this cost considers the area of the connected component as a whole, not the area of each individual
     * reach node, so overlapping areas will only be counted once.
     *
     * @param weight The weight $w$.
     * @param overlap_free If true, we assume that the connected component is always overlap-free.
     *      This allows for a more efficient computation of the area.
     */
    explicit AreaCost(const double weight = 1.0, bool overlap_free = false)
        : AreaCostBase(overlap_free), weight(weight) {
        if (weight < 0.0) {
            throw std::invalid_argument("Weight must be non-negative.");
        }
    }

    /**
     * Compute the cost of the given connected component at the current time step.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The cost of the connected component.
     */
    double compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) override;
};

template <nodes::concepts::BaseSetRepresented T>
double AreaCost<T>::compute_cost(const std::unordered_set<std::shared_ptr<T>> &conn_comp, int time_step) {
    std::vector<sets::Rectangle> position_rectangles;
    position_rectangles.reserve(conn_comp.size());
    for (const auto &node : conn_comp) {
        position_rectangles.push_back(node->get_set().position_rectangle());
    }
    return std::exp(-weight * compute_area(position_rectangles));
}

} // namespace reach_flow::driving_corridor::cost_functions::connected_component
