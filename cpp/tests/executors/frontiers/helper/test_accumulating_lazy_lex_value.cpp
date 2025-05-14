#include "test_accumulating_lazy_lex_value.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp"

using namespace reach_flow::driving_corridor::cost_functions;

AccumulatingLazyLexTester::AccumulatingLazyLexTester(const int non_accumulating, const double path_cost,
                                                     const double current_cost, const double cost_heuristic)
    : non_accumulating(non_accumulating), path_cost(path_cost), current_cost(current_cost),
      cost_heuristic(cost_heuristic),
      acc_lazy_lex_value([this] { return compute_path_cost(); }, [this] { return compute_current_cost(); },
                         [this] { return compute_cost_heuristic(); }),
      acc_lazy_lex_value_with_non_acc([this] { return compute_non_accumulating(); },
                                      [this] { return compute_path_cost(); }, [this] { return compute_current_cost(); },
                                      [this] { return compute_cost_heuristic(); }) {}

int AccumulatingLazyLexTester::compute_non_accumulating() {
    called_non_accumulating = true;
    return non_accumulating;
}

double AccumulatingLazyLexTester::compute_path_cost() {
    called_path_cost = true;
    return path_cost;
}

double AccumulatingLazyLexTester::compute_current_cost() {
    called_current_cost = true;
    return current_cost;
}

double AccumulatingLazyLexTester::compute_cost_heuristic() {
    called_cost_heuristic = true;
    return cost_heuristic;
}

AccumulatingLazyLexValueTest::AccumulatingLazyLexValueTest()
    : value(0, 1, 1, 1), same(0, 0, 3), smaller(-1, 0.5, 0.5, 0.5), larger(0, 0, 2, 4) {}

TEST_F(AccumulatingLazyLexValueTest, Get) {
    const auto current_cost_lazy = value.acc_lazy_lex_value.get_current_cost();
    EXPECT_FALSE(value.called_current_cost);
    const auto current_cost = current_cost_lazy.get<0>();
    EXPECT_EQ(current_cost, value.current_cost);
    EXPECT_FALSE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);

    const auto [path_cost] = value.acc_lazy_lex_value.get_path_cost();
    EXPECT_EQ(path_cost, value.path_cost);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);

    const auto [accumulated_cost] = value.acc_lazy_lex_value.get_accumulated_cost();
    EXPECT_EQ(accumulated_cost, value.path_cost + value.current_cost);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);

    const auto [accumulated_cost_with_future] = value.acc_lazy_lex_value.get_accumulated_cost_with_future();
    EXPECT_EQ(accumulated_cost_with_future, value.path_cost + value.current_cost + value.cost_heuristic);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);

    const auto [accumulated_cost2] = smaller.acc_lazy_lex_value.get_accumulated_cost();
    EXPECT_EQ(accumulated_cost2, smaller.path_cost + smaller.current_cost);
    EXPECT_TRUE(smaller.called_path_cost);
    EXPECT_TRUE(smaller.called_current_cost);
    EXPECT_FALSE(smaller.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, GetWithNonAccumulating) {
    const auto current_cost_lazy = value.acc_lazy_lex_value_with_non_acc.get_current_cost();
    EXPECT_FALSE(value.called_current_cost);
    const auto current_cost = current_cost_lazy.get<0>();
    EXPECT_EQ(current_cost, value.current_cost);
    EXPECT_FALSE(value.called_non_accumulating);
    EXPECT_FALSE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);

    const auto [path_cost] = value.acc_lazy_lex_value_with_non_acc.get_path_cost();
    EXPECT_EQ(path_cost, value.path_cost);
    EXPECT_FALSE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);

    const auto [accumulated_cost] = value.acc_lazy_lex_value_with_non_acc.get_accumulated_cost();
    EXPECT_EQ(accumulated_cost, value.path_cost + value.current_cost);
    EXPECT_FALSE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);

    const auto [accumulated_cost_with_future] =
        value.acc_lazy_lex_value_with_non_acc.get_accumulated_cost_with_future();
    EXPECT_EQ(accumulated_cost_with_future, value.path_cost + value.current_cost + value.cost_heuristic);
    EXPECT_FALSE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);

    const auto [non_accumulating_cost] = value.acc_lazy_lex_value_with_non_acc.get_non_accumulating_cost();
    EXPECT_EQ(non_accumulating_cost, value.non_accumulating);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, EqSame) {
    EXPECT_EQ(value.acc_lazy_lex_value, same.acc_lazy_lex_value);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(same.called_path_cost);
    EXPECT_TRUE(same.called_current_cost);
    EXPECT_TRUE(same.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, EqSameWithNonAccumulating) {
    EXPECT_EQ(value.acc_lazy_lex_value_with_non_acc, same.acc_lazy_lex_value_with_non_acc);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(same.called_non_accumulating);
    EXPECT_TRUE(same.called_path_cost);
    EXPECT_TRUE(same.called_current_cost);
    EXPECT_TRUE(same.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, EqSmaller) {
    EXPECT_NE(value.acc_lazy_lex_value, smaller.acc_lazy_lex_value);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(smaller.called_path_cost);
    EXPECT_TRUE(smaller.called_current_cost);
    EXPECT_TRUE(smaller.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, EqSmallerWithNonAccumulating) {
    EXPECT_NE(value.acc_lazy_lex_value_with_non_acc, smaller.acc_lazy_lex_value_with_non_acc);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_FALSE(value.called_path_cost);
    EXPECT_FALSE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);
    EXPECT_TRUE(smaller.called_non_accumulating);
    EXPECT_FALSE(smaller.called_path_cost);
    EXPECT_FALSE(smaller.called_current_cost);
    EXPECT_FALSE(smaller.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, EqLarger) {
    EXPECT_NE(value.acc_lazy_lex_value, larger.acc_lazy_lex_value);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(larger.called_path_cost);
    EXPECT_TRUE(larger.called_current_cost);
    EXPECT_TRUE(larger.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, EqLargerWithNonAccumulating) {
    EXPECT_NE(value.acc_lazy_lex_value_with_non_acc, larger.acc_lazy_lex_value_with_non_acc);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(larger.called_non_accumulating);
    EXPECT_TRUE(larger.called_path_cost);
    EXPECT_TRUE(larger.called_current_cost);
    EXPECT_TRUE(larger.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, CmpSame) {
    EXPECT_LE(value.acc_lazy_lex_value, same.acc_lazy_lex_value);
    EXPECT_GE(value.acc_lazy_lex_value, same.acc_lazy_lex_value);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(same.called_path_cost);
    EXPECT_TRUE(same.called_current_cost);
    EXPECT_TRUE(same.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, CmpSameWithNonAccumulating) {
    EXPECT_LE(value.acc_lazy_lex_value_with_non_acc, same.acc_lazy_lex_value_with_non_acc);
    EXPECT_GE(value.acc_lazy_lex_value_with_non_acc, same.acc_lazy_lex_value_with_non_acc);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(same.called_non_accumulating);
    EXPECT_TRUE(same.called_path_cost);
    EXPECT_TRUE(same.called_current_cost);
    EXPECT_TRUE(same.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, CmpSmaller) {
    EXPECT_GT(value.acc_lazy_lex_value, smaller.acc_lazy_lex_value);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(smaller.called_path_cost);
    EXPECT_TRUE(smaller.called_current_cost);
    EXPECT_TRUE(smaller.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, CmpSmallerWithNonAccumulating) {
    EXPECT_GT(value.acc_lazy_lex_value_with_non_acc, smaller.acc_lazy_lex_value_with_non_acc);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_FALSE(value.called_path_cost);
    EXPECT_FALSE(value.called_current_cost);
    EXPECT_FALSE(value.called_cost_heuristic);
    EXPECT_TRUE(smaller.called_non_accumulating);
    EXPECT_FALSE(smaller.called_path_cost);
    EXPECT_FALSE(smaller.called_current_cost);
    EXPECT_FALSE(smaller.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, CmpLarger) {
    EXPECT_LT(value.acc_lazy_lex_value, larger.acc_lazy_lex_value);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(larger.called_path_cost);
    EXPECT_TRUE(larger.called_current_cost);
    EXPECT_TRUE(larger.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, CmpLargerWithNonAccumulating) {
    EXPECT_LT(value.acc_lazy_lex_value_with_non_acc, larger.acc_lazy_lex_value_with_non_acc);
    EXPECT_TRUE(value.called_non_accumulating);
    EXPECT_TRUE(value.called_path_cost);
    EXPECT_TRUE(value.called_current_cost);
    EXPECT_TRUE(value.called_cost_heuristic);
    EXPECT_TRUE(larger.called_non_accumulating);
    EXPECT_TRUE(larger.called_path_cost);
    EXPECT_TRUE(larger.called_current_cost);
    EXPECT_TRUE(larger.called_cost_heuristic);
}

TEST_F(AccumulatingLazyLexValueTest, Stream) {
    std::ostringstream os;
    os << value.acc_lazy_lex_value;
    EXPECT_EQ(os.str(), "(3)");
}

TEST_F(AccumulatingLazyLexValueTest, StreamWithNonAccumulating) {
    std::ostringstream os;
    os << value.acc_lazy_lex_value_with_non_acc;
    EXPECT_EQ(os.str(), "(0, 3)");
}
