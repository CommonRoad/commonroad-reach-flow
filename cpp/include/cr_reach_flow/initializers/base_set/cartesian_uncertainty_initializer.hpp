#pragma once

#include "cr_reach_flow/initializers/base_set/base_set_initializable.hpp"
#include "cr_reach_flow/initializers/base_set/uncertainty_initializer.hpp"
#include "cr_reach_flow/initializers/node_initializer.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

namespace reach_flow::initializers::base_set {
class CartesianUncertaintyInitializerBase : private UncertaintyInitializer {
  public:
    // Inherit constructors
    using UncertaintyInitializer::UncertaintyInitializer;

    /**
     * Create a base set from the given initial state with added uncertainty in the Cartesian coordinate system.
     *
     * @param initial_state The initial state of the ego vehicle.
     * @return A base set representing the initial state with added uncertainty.
     */
    reach_flow::sets::BaseSet create_initial_base_set(const State &initial_state) const;
};

template <BaseSetInitializable T> class CartesianUncertaintyInitializer : public NodeInitializer<T>,
                                                                          private CartesianUncertaintyInitializerBase {
  public:
    // Inherit constructors
    using CartesianUncertaintyInitializerBase::CartesianUncertaintyInitializerBase;

    /**
     * Create reach nodes from the given initial state with added uncertainty in the Cartesian coordinate system.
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
