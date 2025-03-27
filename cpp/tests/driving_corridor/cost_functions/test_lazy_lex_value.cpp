#include "test_lazy_lex_value.hpp"

#include "cr_reach_flow/driving_corridor/cost_functions/lazy_lex_value.hpp"

using namespace reach_flow::driving_corridor::cost_functions;

LazyLexTester::LazyLexTester(const bool first, const int second, const double third)
    : first(first), second(second), third(third),
      lazy_lex_value([this] { return compute_first(); }, [this] { return compute_second(); },
                     [this] { return compute_third(); }) {}

bool LazyLexTester::compute_first() {
    called_first = true;
    return first;
}

int LazyLexTester::compute_second() {
    called_second = true;
    return second;
}

double LazyLexTester::compute_third() {
    called_third = true;
    return third;
}

LazyLexValueTest::LazyLexValueTest() : smaller(false, -3), larger(true) {}

TEST_F(LazyLexValueTest, Get) {
    const auto first = value.lazy_lex_value.get<0>();
    EXPECT_EQ(first, value.first);
    EXPECT_TRUE(value.called_first);
    EXPECT_FALSE(value.called_second);
    EXPECT_FALSE(value.called_third);

    const auto &first2 = value.lazy_lex_value.get<0>();
    EXPECT_EQ(first2, value.first);
    EXPECT_TRUE(value.called_first);
    EXPECT_FALSE(value.called_second);
    EXPECT_FALSE(value.called_third);

    auto &third = value.lazy_lex_value.get<2>();
    EXPECT_EQ(third, value.third);
    EXPECT_TRUE(value.called_first);
    EXPECT_FALSE(value.called_second);
    EXPECT_TRUE(value.called_third);

    const auto second = value.lazy_lex_value.get<1>();
    EXPECT_EQ(second, value.second);
    EXPECT_TRUE(value.called_first);
    EXPECT_TRUE(value.called_second);
    EXPECT_TRUE(value.called_third);
}

TEST_F(LazyLexValueTest, EqSame) {
    EXPECT_EQ(value.lazy_lex_value, same.lazy_lex_value);
    EXPECT_TRUE(value.called_first);
    EXPECT_TRUE(value.called_second);
    EXPECT_TRUE(value.called_third);
    EXPECT_TRUE(same.called_first);
    EXPECT_TRUE(same.called_second);
    EXPECT_TRUE(same.called_third);
}

TEST_F(LazyLexValueTest, EqSmaller) {
    EXPECT_NE(value.lazy_lex_value, smaller.lazy_lex_value);
    EXPECT_TRUE(value.called_first);
    EXPECT_TRUE(value.called_second);
    EXPECT_FALSE(value.called_third);
    EXPECT_TRUE(smaller.called_first);
    EXPECT_TRUE(smaller.called_second);
    EXPECT_FALSE(smaller.called_third);
}

TEST_F(LazyLexValueTest, EqLarger) {
    EXPECT_NE(value.lazy_lex_value, larger.lazy_lex_value);
    EXPECT_TRUE(value.called_first);
    EXPECT_FALSE(value.called_second);
    EXPECT_FALSE(value.called_third);
    EXPECT_TRUE(larger.called_first);
    EXPECT_FALSE(larger.called_second);
    EXPECT_FALSE(larger.called_third);
}

TEST_F(LazyLexValueTest, CmpSame) {
    EXPECT_LE(value.lazy_lex_value, same.lazy_lex_value);
    EXPECT_GE(value.lazy_lex_value, same.lazy_lex_value);
    EXPECT_TRUE(value.called_first);
    EXPECT_TRUE(value.called_second);
    EXPECT_TRUE(value.called_third);
    EXPECT_TRUE(same.called_first);
    EXPECT_TRUE(same.called_second);
    EXPECT_TRUE(same.called_third);
}

TEST_F(LazyLexValueTest, CmpSmaller) {
    EXPECT_GT(value.lazy_lex_value, smaller.lazy_lex_value);
    EXPECT_TRUE(value.called_first);
    EXPECT_TRUE(value.called_second);
    EXPECT_FALSE(value.called_third);
    EXPECT_TRUE(smaller.called_first);
    EXPECT_TRUE(smaller.called_second);
    EXPECT_FALSE(smaller.called_third);
}

TEST_F(LazyLexValueTest, CmpLarger) {
    EXPECT_LT(value.lazy_lex_value, larger.lazy_lex_value);
    EXPECT_TRUE(value.called_first);
    EXPECT_FALSE(value.called_second);
    EXPECT_FALSE(value.called_third);
    EXPECT_TRUE(larger.called_first);
    EXPECT_FALSE(larger.called_second);
    EXPECT_FALSE(larger.called_third);
}

TEST_F(LazyLexValueTest, Stream) {
    std::ostringstream os;
    os << value.lazy_lex_value;
    EXPECT_EQ(os.str(), "(0, 0, 0)");
}

TEST_F(LazyLexValueTest, StructuredBinding) {
    const auto &[first, second, third] = value.lazy_lex_value;
    EXPECT_EQ(first, value.first);
    EXPECT_EQ(second, value.second);
    EXPECT_EQ(third, value.third);
    EXPECT_TRUE(value.called_first);
    EXPECT_TRUE(value.called_second);
    EXPECT_TRUE(value.called_third);
}
