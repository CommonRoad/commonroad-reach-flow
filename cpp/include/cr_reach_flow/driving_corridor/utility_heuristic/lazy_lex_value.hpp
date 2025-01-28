#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"

#include <concepts>

namespace reach_flow::driving_corridor::utility_heuristic {
template <typename T, std::totally_ordered... Us> class LazyLexValue {
  private:
    std::tuple<std::shared_ptr<connected_component::ConnectedComponentUtility<T, Us>>...> utility_heuristics;
    std::unordered_set<std::shared_ptr<T>> conn_comp;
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
        auto &lhs = std::get<I>(utility_values);
        if (!lhs.has_value()) {
            lhs = std::get<I>(utility_heuristics)->compute_utility(conn_comp, time_step);
        }
        auto &rhs = std::get<I>(other.utility_values);
        if (!rhs.has_value()) {
            rhs = std::get<I>(other.utility_heuristics)->compute_utility(other.conn_comp, other.time_step);
        }
        if constexpr (I + 1 != sizeof...(Us)) {
            if (auto cmp = lhs.value() <=> rhs.value(); cmp != 0) {
                return cmp;
            } else {
                return compare<I + 1>(other);
            }
        } else {
            return lhs.value() <=> rhs.value();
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

    auto operator<=>(const LazyLexValue &other) const { return compare(other); }

    bool operator==(const LazyLexValue &other) const { return compare(other) == 0; }
};
} // namespace reach_flow::driving_corridor::utility_heuristic
