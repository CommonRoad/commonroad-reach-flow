#include "automaton_states.hpp"

namespace nb = nanobind;
using reach_flow::model_checking::AutState;
using reach_flow::model_checking::AutStateSet;
using reach_flow::model_checking::SpotState;

AutState pybind_helper::state_from_python(const nb::tuple &py_state) {
    auto state = AutState{};
    for (size_t i = 0; i < py_state.size(); ++i) {
        state.push_back(nb::cast<SpotState>(py_state[i]));
    }
    return state;
}

nb::tuple pybind_helper::state_to_python(const AutState &state) {
    // See https://github.com/wjakob/nanobind/discussions/77
    auto py_state = nb::steal<nb::tuple>(PyTuple_New(state.size()));
    for (size_t i = 0; i < state.size(); ++i) {
        nb::object py_state_i = nb::cast(state[i]);
        NB_TUPLE_SET_ITEM(py_state.ptr(), i, py_state_i.inc_ref().ptr());
    }
    return py_state;
}

AutStateSet pybind_helper::state_set_from_python(const std::set<nb::tuple> &py_states) {
    auto states = AutStateSet{};
    for (const auto &py_state : py_states) {
        states.insert(state_from_python(py_state));
    }
    return states;
}

std::set<nb::tuple> pybind_helper::state_set_to_python(const AutStateSet &states) {
    auto py_states = std::set<nb::tuple>{};
    for (const auto &state : states) {
        py_states.insert(state_to_python(state));
    }
    return py_states;
}
