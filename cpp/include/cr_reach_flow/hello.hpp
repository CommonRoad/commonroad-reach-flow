#pragma once

#include <iostream>
#include <string>

namespace reach_flow {
template <typename T> concept SemanticallyAnnotated = requires(T v, int x) {
    { v.get_label() } -> std::convertible_to<int>;
    { v.set_label(x) } -> std::same_as<void>;
};

struct Labeled {
    int label;
    [[nodiscard]] inline int get_label() const { return label; }
    inline void set_label(int x) { label = x; }
};

struct UnLabeled {
    int label;
};

std::string hello();

void use_annotated(SemanticallyAnnotated auto const &v) { std::cout << v.get_label() << std::endl; }
} // namespace reach_flow
