#pragma once

#include <concepts>
#include <functional>
#include <optional>
#include <ostream>

namespace reach_flow::driving_corridor::cost_functions {
template <std::totally_ordered... Ts> class LazyLexValue {
  private:
    mutable std::tuple<std::optional<std::function<Ts()>>...> closures;
    mutable std::tuple<std::optional<Ts>...> values;

    /**
     * Compare this lazy lexicographic value with another one.
     *
     * Values are computed lazily and cached for future comparisons.
     * Internally, this function performs compile-time recursion on the tuples.
     *
     * @tparam I The index of the current value.
     * @param other The other lazy lexicographic value to compare with.
     * @return The comparison result.
     */
    template <size_t I = 0> decltype(std::declval<std::tuple<Ts...>>() <=> std::declval<std::tuple<Ts...>>())
    compare(const LazyLexValue &other) const {
        const auto &lhs = get<I>();
        const auto &rhs = other.get<I>();
        if constexpr (I + 1 != sizeof...(Ts)) {
            if (auto cmp = lhs <=> rhs; cmp != 0) {
                return cmp;
            } else {
                return compare<I + 1>(other);
            }
        } else {
            return lhs <=> rhs;
        }
    }

    template <size_t I> void compute() const {
        auto &opt = std::get<I>(values);
        if (!opt.has_value()) {
            auto &closure = std::get<I>(closures);
            opt = closure.value()();
            // Drop the closure after evaluating it
            closure.reset();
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
    explicit LazyLexValue(std::function<Ts()>... closures)
        : closures(std::make_tuple(std::optional<std::function<Ts()>>(closures)...)) {}

    /**
     * Get the value at the given index.
     *
     * @tparam I The index.
     * @return The value as const reference.
     */
    template <size_t I> const auto &get() const {
        compute<I>();
        return std::get<I>(values).value();
    }

    /**
     * Get the value at the given index.
     *
     * @tparam I The index.
     * @return The value as lvalue reference.
     */
    template <size_t I> auto &get() & {
        compute<I>();
        return std::get<I>(values).value();
    }

    /**
     * Get the value at the given index.
     *
     * @tparam I The index.
     * @return The value as rvalue reference.
     */
    template <size_t I> auto &&get() && {
        compute<I>();
        return std::move(std::get<I>(values).value());
    }

    auto operator<=>(const LazyLexValue &other) const { return compare(other); }

    bool operator==(const LazyLexValue &other) const { return compare(other) == 0; }
};

// explicit instantiation for empty tuple
template <> class LazyLexValue<> {
  public:
    auto operator<=>(const LazyLexValue &) const = default;

    bool operator==(const LazyLexValue &) const = default;
};

template <size_t I = 0, std::totally_ordered... Ts>
std::ostream &operator<<(std::ostream &os, const LazyLexValue<Ts...> &lazy_lex_value) {
    if constexpr (I == 0) {
        os << "(";
        if constexpr (sizeof...(Ts) > 0) {
            os << lazy_lex_value.template get<I>();
            operator<< <I + 1, Ts...>(os, lazy_lex_value);
        }
        os << ")";
    } else if constexpr (I < sizeof...(Ts)) {
        os << ", " << lazy_lex_value.template get<I>();
        operator<< <I + 1, Ts...>(os, lazy_lex_value);
    }
    return os;
}

} // namespace reach_flow::driving_corridor::cost_functions

namespace std {
template <typename... Ts> struct tuple_size<reach_flow::driving_corridor::cost_functions::LazyLexValue<Ts...>>
    : std::integral_constant<size_t, sizeof...(Ts)> {};

template <size_t I, typename... Ts>
struct tuple_element<I, reach_flow::driving_corridor::cost_functions::LazyLexValue<Ts...>> {
    using type = std::tuple_element_t<I, std::tuple<Ts...>>;
};
} // namespace std
