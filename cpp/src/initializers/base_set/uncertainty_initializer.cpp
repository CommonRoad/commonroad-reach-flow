#include "cr_reach_flow/initializers/base_set/uncertainty_initializer.hpp"

#include <stdexcept>

using namespace reach_flow::initializers::base_set;

UncertaintyInitializer::UncertaintyInitializer(double x_pos_uncertainty, double x_v_uncertainty,
                                               double y_pos_uncertainty, double y_v_uncertainty)
    : x_pos_uncertainty(x_pos_uncertainty), x_v_uncertainty(x_v_uncertainty), y_pos_uncertainty(y_pos_uncertainty),
      y_v_uncertainty(y_v_uncertainty) {
    if (x_pos_uncertainty <= 0 || x_v_uncertainty <= 0 || y_pos_uncertainty <= 0 || y_v_uncertainty <= 0) {
        throw std::invalid_argument("Uncertainty must be larger than 0.");
    }
}
