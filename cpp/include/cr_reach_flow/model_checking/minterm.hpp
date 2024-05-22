#pragma once

#include <boost/functional/hash.hpp>

#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace reach_flow::model_checking {
using Literal = std::pair<std::string, bool>;
using LiteralSet = std::unordered_set<Literal>;
using Minterm = LiteralSet;
template <typename T> using MintermMap = std::unordered_map<const Minterm, T>;

} // namespace reach_flow::model_checking

namespace std {
template <> struct hash<reach_flow::model_checking::Literal> {
    size_t operator()(const reach_flow::model_checking::Literal &literal) const { return boost::hash_value(literal); }
};

template <> struct hash<reach_flow::model_checking::LiteralSet> {
    size_t operator()(const reach_flow::model_checking::LiteralSet &literal_set) const {
        size_t seed = literal_set.size();
        for (const auto &literal : literal_set) {
            seed ^= boost::hash_value(literal);
        }
        return seed;
    }
};
} // namespace std
