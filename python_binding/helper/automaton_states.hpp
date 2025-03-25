#pragma once

#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <pybind11/pybind11.h>

// Helper functions to convert between Python and C++ types of the automaton states used in model checking.
// In C++, we use vectors to represent the states, since the size of tuples has to be known at compile time.
// In Python, we use tuples, since lists (i.e., vectors) are not hashable and thus cannot be stored in a set.

namespace pybind_helper {
reach_flow::model_checking::State state_from_python(const pybind11::tuple &py_state);

pybind11::tuple state_to_python(const reach_flow::model_checking::State &state);

reach_flow::model_checking::StateSet state_set_from_python(const std::set<pybind11::tuple> &py_states);

std::set<pybind11::tuple> state_set_to_python(const reach_flow::model_checking::StateSet &states);
} // namespace pybind_helper
