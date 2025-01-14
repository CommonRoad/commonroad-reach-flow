#include "pybind_model_checking.hpp"

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/model_checking/predicates/predicate_config.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::model_checking;

using predicates::PredicateConfiguration;

void export_model_checking(py::module &module) {
    auto model_checking = module.def_submodule("model_checking", "Utility classes related to LTLf model checking.");

    py::class_<FiniteAutomaton, std::shared_ptr<FiniteAutomaton>>(model_checking, "FiniteAutomaton")
        .def(py::init<const std::vector<std::string> &, bool, int>(), py::arg("ltlf_formulas"),
             py::arg("complete") = false, py::arg("mode") = 0)
        .def_property_readonly("initial_state", &FiniteAutomaton::initial_state)
        .def("is_accepting_state", &FiniteAutomaton::is_accepting_state, py::arg("state"))
        .def("multi_transitions_from", &FiniteAutomaton::multi_transitions_from, py::arg("states"))
        .def("num_trapped", &FiniteAutomaton::num_trapped, py::arg("state"));

    py::class_<PredicateConfiguration>(model_checking, "PredicateConfiguration")
        .def(py::init<>())
        .def_readwrite("traffic_rule_params", &PredicateConfiguration::traffic_rule_params)
        .def_readwrite("ego_length", &PredicateConfiguration::ego_length)
        .def_readwrite("ego_width", &PredicateConfiguration::ego_width)
        .def_readwrite("ego_reaction_time", &PredicateConfiguration::ego_reaction_time)
        .def_readwrite("ego_deceleration", &PredicateConfiguration::ego_deceleration);
}
