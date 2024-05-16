#pragma once

#include "cr_reach_flow/initializers/base_set/base_set_initializable.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::initializers::base_set {
class CartesianUncertaintyInitializerBase {
  private:
    double x_pos_uncertainty{default_uncertainty};
    double x_v_uncertainty{default_uncertainty};
    double y_pos_uncertainty{default_uncertainty};
    double y_v_uncertainty{default_uncertainty};

  protected:
    static constexpr double default_uncertainty{0.01};

  public:
    /**
     * Create a Cartesian uncertainty initializer with the given uncertainties.
     *
     * @param x_pos_uncertainty Uncertainty in the x-position.
     * @param x_v_uncertainty Uncertainty in the x-velocity.
     * @param y_pos_uncertainty Uncertainty in the y-position.
     * @param y_v_uncertainty Uncertainty in the y-velocity.
     */
    CartesianUncertaintyInitializerBase(double x_pos_uncertainty, double x_v_uncertainty, double y_pos_uncertainty,
                                        double y_v_uncertainty);

    /**
     * Create a base set from the given initial state with added uncertainty.
     *
     * @param initial_state The initial state of the ego vehicle.
     * @return A base set representing the initial state with added uncertainty.
     */
    reach_flow::sets::BaseSet create_initial_base_set(const State &initial_state) const;
};

template <BaseSetInitializable T> class CartesianUncertaintyInitializer : public NodeInitializer<T>,
                                                                          private CartesianUncertaintyInitializerBase {

  public:
    /**
     * Create a Cartesian uncertainty initializer with the given uncertainties.
     *
     * @param x_pos_uncertainty Uncertainty in the x-position.
     * @param x_v_uncertainty Uncertainty in the x-velocity.
     * @param y_pos_uncertainty Uncertainty in the y-position.
     * @param y_v_uncertainty Uncertainty in the y-velocity.
     */
    CartesianUncertaintyInitializer(double x_pos_uncertainty, double x_v_uncertainty, double y_pos_uncertainty,
                                    double y_v_uncertainty)
        : CartesianUncertaintyInitializerBase(x_pos_uncertainty, x_v_uncertainty, y_pos_uncertainty, y_v_uncertainty) {}

    /**
     * Create a Cartesian uncertainty initializer with the given uncertainties.
     *
     * @param x_uncertainty Uncertainty in x-direction.
     * @param y_uncertainty Uncertainty in y-direction.
     */
    CartesianUncertaintyInitializer(double x_uncertainty, double y_uncertainty)
        : CartesianUncertaintyInitializer(x_uncertainty, x_uncertainty, y_uncertainty, y_uncertainty) {}

    /**
     * Create a Cartesian uncertainty initializer with the given uncertainty.
     *
     * @param uncertainty Uncertainty in x- and y-direction.
     */
    CartesianUncertaintyInitializer(double uncertainty) : CartesianUncertaintyInitializer(uncertainty, uncertainty) {}

    /**
     * Create a Cartesian uncertainty initializer with default uncertainties.
     */
    CartesianUncertaintyInitializer() : CartesianUncertaintyInitializer(default_uncertainty) {}

    /**
     * Create reach nodes from the given initial state with added uncertainty.
     *
     * @param initial_state Initial state of the ego vehicle.
     * @return A vector of the reach nodes representing the initial state with added uncertainty (size is always 1).
     */
    std::vector<T> initialize(const State &initial_state) override;
};

template <BaseSetInitializable T>
std::vector<T> CartesianUncertaintyInitializer<T>::initialize(const State &initial_state) {
    return {T{create_initial_base_set(initial_state)}};
}

} // namespace reach_flow::initializers::base_set
