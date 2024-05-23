#pragma once

#include <boost/functional/hash.hpp>

#include <set>
#include <unordered_map>
#include <utility>

namespace reach_flow::model_checking {
using Literal = std::pair<std::string, bool>;
template <typename T> using LiteralMap = std::unordered_map<Literal, T, boost::hash<Literal>>;
using LiteralSet = std::set<Literal>;
using Minterm = LiteralSet;
template <typename T> using MintermMap = std::unordered_map<Minterm, T, boost::hash<Minterm>>;
} // namespace reach_flow::model_checking
