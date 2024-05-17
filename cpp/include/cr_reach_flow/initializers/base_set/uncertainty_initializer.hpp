#pragma once

namespace reach_flow::initializers::base_set {
class UncertaintyInitializer {
  protected:
    double x_pos_uncertainty{default_uncertainty};
    double x_v_uncertainty{default_uncertainty};
    double y_pos_uncertainty{default_uncertainty};
    double y_v_uncertainty{default_uncertainty};

    static constexpr double default_uncertainty{0.01};

  public:
    /**
     * Create an uncertainty initializer with the given uncertainties.
     *
     * @param x_pos_uncertainty Uncertainty in the x-position.
     * @param x_v_uncertainty Uncertainty in the x-velocity.
     * @param y_pos_uncertainty Uncertainty in the y-position.
     * @param y_v_uncertainty Uncertainty in the y-velocity.
     */
    UncertaintyInitializer(double x_pos_uncertainty, double x_v_uncertainty, double y_pos_uncertainty,
                           double y_v_uncertainty);

    /**
     * Create an uncertainty initializer with the given uncertainties.
     *
     * @param x_uncertainty Uncertainty in x-direction.
     * @param y_uncertainty Uncertainty in y-direction.
     */
    UncertaintyInitializer(double x_uncertainty, double y_uncertainty)
        : UncertaintyInitializer(x_uncertainty, x_uncertainty, y_uncertainty, y_uncertainty) {}

    /**
     * Create an uncertainty initializer with the given uncertainty.
     *
     * @param uncertainty Uncertainty in x- and y-direction.
     */
    explicit UncertaintyInitializer(double uncertainty) : UncertaintyInitializer(uncertainty, uncertainty) {}

    /**
     * Create an uncertainty initializer with default uncertainties.
     */
    UncertaintyInitializer() : UncertaintyInitializer(default_uncertainty) {}
};

} // namespace reach_flow::initializers::base_set
