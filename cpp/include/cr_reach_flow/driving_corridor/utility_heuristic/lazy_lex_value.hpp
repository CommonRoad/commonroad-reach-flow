#pragma once

#include <concepts>
#include <functional>

namespace reach_flow::driving_corridor::utility_heuristic {
template <std::totally_ordered... Us> class LazyLexValue {
  private:
    mutable std::tuple<std::optional<std::function<Us()>>...> closures;
    mutable std::tuple<std::optional<Us>...> values;

    /**
     * Compare this lazy lexicographic value with another one.
     *
     * Values are computed lazily and cached for future comparisons.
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
     * Create a tuple for lazy lexicographic comparison.
     *
     * This means, tuple values are computed only when needed in the lexicographic comparison.
     *
     * @param closures The closures to compute the tuple values.
     */
    explicit LazyLexValue(std::tuple<std::function<Us()>...> closures)
        : closures(
              std::apply([](auto &&...funcs) { return std::make_tuple(std::optional<std::function<Us()>>(funcs)...); },
                         closures)) {}

    /**
     * Get the value at the given index.
     *
     * @tparam I The index.
     * @return The value.
     */
    template <size_t I> const decltype(std::get<I>(std::declval<std::tuple<Us...>>())) &get() const {
        auto &opt = std::get<I>(values);
        if (!opt.has_value()) {
            auto &closure = std::get<I>(closures);
            opt = closure.value()();
            // Drop the closure after evaluating it
            closure.reset();
        }
        return opt.value();
    }

    auto operator<=>(const LazyLexValue &other) const { return compare(other); }

    bool operator==(const LazyLexValue &other) const { return compare(other) == 0; }
};
} // namespace reach_flow::driving_corridor::utility_heuristic
