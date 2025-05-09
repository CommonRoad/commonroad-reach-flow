#pragma once

#include "cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp"

#include <concepts>
#include <functional>
#include <memory>

namespace reach_flow::executors::frontiers::helper {
template <std::totally_ordered... Us>
    requires(sizeof...(Us) <= 1)
class AccumulatingLazyLexValue {
  private:
    std::shared_ptr<driving_corridor::cost_functions::LazyLexValue<Us..., double, double, double>> storage;
    driving_corridor::cost_functions::LazyLexValue<Us..., double> comparison;

    static constexpr size_t start_doubles = sizeof...(Us);

  public:
    /**
     * Create a lazy lexicographic value that accumulates cost along paths.
     *
     * The accumulating part consists of two doubles: path cost so far and the cost of the current node.
     * The third double tracks the estimated future cost according to some heuristic, but is not accumulated.
     * In addition, there is a non-accumulating part.
     *
     * @param closure A closure to compute the non-accumulating value.
     * @param compute_path_cost A closure to compute the path cost so far.
     * @param compute_current_cost A closure to compute the cost of the current node.
     * @param compute_cost_heuristic A closure to estimate future cost according to some heuristic.
     */
    AccumulatingLazyLexValue(std::function<Us()>... closure, std::function<double()> compute_path_cost,
                             std::function<double()> compute_current_cost,
                             std::function<double()> compute_cost_heuristic)
        requires(sizeof...(Us) == 1)
        : storage(std::make_shared<driving_corridor::cost_functions::LazyLexValue<Us..., double, double, double>>(
              std::move(closure)..., std::move(compute_path_cost), std::move(compute_current_cost),
              std::move(compute_cost_heuristic))),
          comparison(std::function([store = this->storage] { return store->template get<0>(); }),
                     std::function([store = this->storage] {
                         return store->template get<start_doubles>() + store->template get<start_doubles + 1>() +
                                store->template get<start_doubles + 2>();
                     })) {}

    /**
     * Create a lazy lexicographic value that accumulates cost along paths.
     *
     * The accumulating part consists of two doubles: path cost so far and the cost of the current node.
     * The third double tracks the estimated future cost according to some heuristic, but is not accumulated.
     *
     * @param compute_path_cost A closure to compute the path cost so far.
     * @param compute_current_cost A closure to compute the cost of the current node.
     * @param compute_cost_heuristic A closure to estimate future cost according to some heuristic.
     */
    AccumulatingLazyLexValue(std::function<double()> compute_path_cost, std::function<double()> compute_current_cost,
                             std::function<double()> compute_cost_heuristic)
        requires(sizeof...(Us) == 0)
        : storage(std::make_shared<driving_corridor::cost_functions::LazyLexValue<Us..., double, double, double>>(
              std::move(compute_path_cost), std::move(compute_current_cost), std::move(compute_cost_heuristic))),
          comparison(std::function([store = this->storage] {
              return store->template get<start_doubles>() + store->template get<start_doubles + 1>() +
                     store->template get<start_doubles + 2>();
          })) {}

    auto operator<=>(const AccumulatingLazyLexValue &other) const { return comparison <=> other.comparison; }

    auto operator==(const AccumulatingLazyLexValue &other) const { return comparison == other.comparison; }

    /**
     * Lazily get the non-accumulating cost.
     *
     * @return A lazy cost value.
     */
    driving_corridor::cost_functions::LazyLexValue<Us...> get_non_accumulating_cost() const
        requires(sizeof...(Us) == 1)
    {
        return driving_corridor::cost_functions::LazyLexValue{
            std::function([store = storage] { return store->template get<0>(); })};
    }

    /**
     * Lazily get the path cost.
     *
     * @return A lazy double.
     */
    driving_corridor::cost_functions::LazyLexValue<double> get_path_cost() const {
        return driving_corridor::cost_functions::LazyLexValue{
            std::function([store = storage] { return store->template get<start_doubles>(); })};
    }

    /**
     * Lazily get the cost of the current node.
     *
     * @return A lazy double.
     */
    driving_corridor::cost_functions::LazyLexValue<double> get_current_cost() const {
        return driving_corridor::cost_functions::LazyLexValue{
            std::function([store = storage] { return store->template get<start_doubles + 1>(); })};
    }

    /**
     * Lazily get the accumulated cost.
     *
     * @return A lazy double.
     */
    driving_corridor::cost_functions::LazyLexValue<double> get_accumulated_cost() const {
        return driving_corridor::cost_functions::LazyLexValue{std::function([store = storage] {
            return store->template get<start_doubles>() + store->template get<start_doubles + 1>();
        })};
    }

    /**
     * Lazily get the accumulated cost including the heuristic estimate for future costs.
     *
     * @return A lazy double.
     */
    driving_corridor::cost_functions::LazyLexValue<double> get_accumulated_cost_with_future() const {
        return driving_corridor::cost_functions::LazyLexValue{std::function([store = storage] {
            return store->template get<start_doubles>() + store->template get<start_doubles + 1>() +
                   store->template get<start_doubles + 2>();
        })};
    }

    friend std::ostream &operator<<(std::ostream &os, const AccumulatingLazyLexValue &accumulating_lazy_lex_value) {
        os << accumulating_lazy_lex_value.comparison;
        return os;
    }
};
} // namespace reach_flow::executors::frontiers::helper
