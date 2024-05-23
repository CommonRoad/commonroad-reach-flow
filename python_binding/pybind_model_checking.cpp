#include "pybind_model_checking.hpp"

#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::model_checking;

void export_model_checking(py::module &module) {
    auto model_checking = module.def_submodule("model_checking", "Utility classes for LTLf model checking with spot.");

    py::class_<FiniteAutomaton, std::shared_ptr<FiniteAutomaton>>(model_checking, "FiniteAutomaton")
        .def(py::init<const std::vector<std::string> &, int>(), py::arg("ltlf_formulas"), py::arg("mode") = 0)
        .def_property_readonly("initial_state", &FiniteAutomaton::initial_state)
        .def("is_accepting_state", &FiniteAutomaton::is_accepting_state, py::arg("state"))
        .def("transitions_from", &FiniteAutomaton::transitions_from, py::arg("states"))
        .def("multi_transitions_from", &FiniteAutomaton::multi_transitions_from, py::arg("states"));
}
