#include "automaton_states.hpp"

namespace py = pybind11;
using reach_flow::model_checking::SpotState;
using reach_flow::model_checking::State;
using reach_flow::model_checking::StateSet;

State pybind_helper::state_from_python(const pybind11::tuple &py_state) {
    auto state = State{};
    for (size_t i = 0; i < py_state.size(); ++i) {
        state.push_back(py_state[i].cast<SpotState>());
    }
    return state;
}

py::tuple pybind_helper::state_to_python(const State &state) {
    auto py_state = py::tuple(state.size());
    for (size_t i = 0; i < state.size(); ++i) {
        py_state[i] = state[i];
    }
    return py_state;
}

StateSet pybind_helper::state_set_from_python(const std::set<py::tuple> &py_states) {
    auto states = StateSet{};
    for (const auto &py_state : py_states) {
        states.insert(state_from_python(py_state));
    }
    return states;
}

std::set<py::tuple> pybind_helper::state_set_to_python(const StateSet &states) {
    auto py_states = std::set<py::tuple>{};
    for (const auto &state : states) {
        py_states.insert(state_to_python(state));
    }
    return py_states;
}
