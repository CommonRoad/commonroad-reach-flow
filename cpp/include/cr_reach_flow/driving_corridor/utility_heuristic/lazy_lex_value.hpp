#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"

#include <concepts>

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T, std::totally_ordered... Us> class LazyLexValue {
  private:
    mutable std::tuple<std::shared_ptr<connected_component::ConnectedComponentUtility<T, Us>>...> utility_heuristics;
    mutable std::optional<std::unordered_set<std::shared_ptr<T>>> conn_comp;
    mutable size_t computed = 0;
    // This cannot be const if we want to use this with std::ranges::sort (and similar),
    // but I don't exactly understand why
    int time_step;
    mutable std::tuple<std::optional<Us>...> utility_values;

    /**
     * Compare this lazy lexicographic value with another one.
     *
     * Heuristics are evaluated lazily and cached for future comparisons.
     * Internally, this function performs compile-time recursion on the tuples.
     *
     * @tparam I The index of the current heuristic.
     * @param other The other lazy lexicographic value to compare with.
     * @return The comparison result.
     */
    template <size_t I = 0> decltype(std::declval<std::tuple<Us...>>() <=> std::declval<std::tuple<Us...>>())
    compare(const LazyLexValue &other) const {
        const auto &lhs = get<I>();
        const auto &rhs = other.get<I>();
        if constexpr (I + 1 != sizeof...(Us)) {
            if (auto cmp = lhs <=> rhs; cmp != 0) {
                return cmp;
            } else {
                return compare<I + 1>(other);
            }
        } else {
            return lhs <=> rhs;
        }
    }

  public:
    /**
     * Create a value for lazily evaluating a lexicographic utility.
     *
     * This means, the sub-heuristics are evaluated only when needed in the lexicographic comparison.
     *
     * @param utility_heuristics The sub-heuristics.
     * @param conn_comp The connected component to apply the heuristics to.
     * @param time_step The time step for computing the heuristic.
     */
    LazyLexValue(
        std::tuple<std::shared_ptr<connected_component::ConnectedComponentUtility<T, Us>>...> utility_heuristics,
        std::unordered_set<std::shared_ptr<T>> conn_comp, int time_step)
        : utility_heuristics(std::move(utility_heuristics)), conn_comp(std::move(conn_comp)), time_step(time_step) {}

    /**
     * Get the value at the given index.
     *
     * @tparam I The index.
     * @return The value.
     */
    template <size_t I> const decltype(std::get<I>(std::declval<std::tuple<Us...>>())) &get() const {
        auto &opt = std::get<I>(utility_values);
        if (!opt.has_value()) {
            auto &heuristic = std::get<I>(utility_heuristics);
            opt = heuristic->compute_utility(conn_comp.value(), time_step);
            // Drop the utility heuristic after it has been computed
            heuristic.reset();
            // If we computed all values already, we can drop the connected component
            ++computed;
            if (computed == sizeof...(Us)) {
                conn_comp.reset();
            }
        }
        return opt.value();
    }

    auto operator<=>(const LazyLexValue &other) const { return compare(other); }

    bool operator==(const LazyLexValue &other) const { return compare(other) == 0; }
};
} // namespace reach_flow::driving_corridor::utility_heuristic
