#pragma once

#include "cr_reach_flow/initializers/base_set/uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/nodes/concepts/base_set_initializable.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <geometry/curvilinear_coordinate_system.h>

#include <memory>
#include <utility>

namespace reach_flow::initializers::base_set {
class CurvilinearUncertaintyInitializerBase : private UncertaintyInitializer {
  private:
    const std::shared_ptr<const geometry::CurvilinearCoordinateSystem> ccs;

  public:
    /**
     * Create a Curvilinear uncertainty initializer with the given uncertainties.
     *
     * @param ccs The curvilinear coordinate system.
     * @param x_pos_uncertainty Uncertainty in the x-position.
     * @param x_v_uncertainty Uncertainty in the x-velocity.
     * @param y_pos_uncertainty Uncertainty in the y-position.
     * @param y_v_uncertainty Uncertainty in the y-velocity.
     */
    CurvilinearUncertaintyInitializerBase(std::shared_ptr<const geometry::CurvilinearCoordinateSystem> ccs,
                                          double x_pos_uncertainty, double x_v_uncertainty, double y_pos_uncertainty,
                                          double y_v_uncertainty)
        : UncertaintyInitializer(x_pos_uncertainty, x_v_uncertainty, y_pos_uncertainty, y_v_uncertainty),
          ccs(std::move(ccs)) {}

    /**
     * Create a Curvilinear uncertainty initializer with the given uncertainties.
     *
     * @param ccs The curvilinear coordinate system.
     * @param x_uncertainty Uncertainty in x-direction.
     * @param y_uncertainty Uncertainty in y-direction.
     */
    CurvilinearUncertaintyInitializerBase(std::shared_ptr<const geometry::CurvilinearCoordinateSystem> ccs,
                                          double x_uncertainty, double y_uncertainty)
        : UncertaintyInitializer(x_uncertainty, y_uncertainty), ccs(std::move(ccs)) {}

    /**
     * Create a Curvilinear uncertainty initializer with the given uncertainty.
     *
     * @param ccs The curvilinear coordinate system.
     * @param uncertainty Uncertainty in x- and y-direction.
     */
    CurvilinearUncertaintyInitializerBase(std::shared_ptr<const geometry::CurvilinearCoordinateSystem> ccs,
                                          double uncertainty)
        : UncertaintyInitializer(uncertainty), ccs(std::move(ccs)) {}

    /**
     * Create a Curvilinear uncertainty initializer with default uncertainties.
     *
     * @param ccs The curvilinear coordinate system.
     */
    explicit CurvilinearUncertaintyInitializerBase(std::shared_ptr<const geometry::CurvilinearCoordinateSystem> ccs)
        : ccs(std::move(ccs)) {}

    /**
     * Create a base set from the given initial state with added uncertainty in the curvilinear coordinate system.
     *
     * @param initial_state The initial state of the ego vehicle.
     * @return A base set representing the initial state with added uncertainty.
     */
    sets::BaseSet create_initial_base_set(const State &initial_state) const;
};

template <nodes::concepts::BaseSetInitializable T>
class CurvilinearUncertaintyInitializer : public NodeInitializer<T>, private CurvilinearUncertaintyInitializerBase {
  public:
    // Inherit constructors
    using CurvilinearUncertaintyInitializerBase::CurvilinearUncertaintyInitializerBase;

    /**
     * Create reach nodes from the given initial state with added uncertainty in the curvilinear coordinate system.
     *
     * @param initial_state Initial state of the ego vehicle.
     * @return A vector of the reach nodes representing the initial state with added uncertainty (size is always 1).
     */
    std::vector<T> initialize(const State &initial_state) override;
};

template <nodes::concepts::BaseSetInitializable T>
std::vector<T> CurvilinearUncertaintyInitializer<T>::initialize(const State &initial_state) {
    return {T{create_initial_base_set(initial_state)}};
}

} // namespace reach_flow::initializers::base_set
