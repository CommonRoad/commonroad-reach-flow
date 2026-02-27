#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <nanobind/nanobind.h>

// Helper functions to convert between Python and C++ types of the automaton states used in model checking.
// In C++, we use vectors to represent the states, since the size of tuples has to be known at compile time.
// In Python, we use tuples, since lists (i.e., vectors) are not hashable and thus cannot be stored in a set.

namespace pybind_helper {
reach_flow::model_checking::AutState state_from_python(const nanobind::tuple &py_state);

nanobind::tuple state_to_python(const reach_flow::model_checking::AutState &state);

reach_flow::model_checking::AutStateSet state_set_from_python(const std::set<nanobind::tuple> &py_states);

std::set<nanobind::tuple> state_set_to_python(const reach_flow::model_checking::AutStateSet &states);
} // namespace pybind_helper
