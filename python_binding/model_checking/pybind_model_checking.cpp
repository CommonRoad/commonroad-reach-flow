#include "pybind_model_checking.hpp"

#include "../helper/automaton_states.hpp"

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/model_checking/predicates/predicate_config.hpp"

#include <pybind11/stl.h>

using namespace reach_flow::model_checking;

using predicates::PredicateConfiguration;

void export_model_checking(py::module &module) {
    auto model_checking = module.def_submodule("model_checking", "Cost classes related to LTLf model checking.");

    py::class_<FiniteAutomaton, std::shared_ptr<FiniteAutomaton>>(model_checking, "FiniteAutomaton")
        .def(py::init<const std::vector<std::string> &, bool, int>(), py::arg("ltlf_formulas"),
             py::arg("complete") = false, py::arg("mode") = 0)
        .def_property_readonly(
            "initial_state",
            [](const FiniteAutomaton &self) { return pybind_helper::state_to_python(self.initial_state()); })
        .def(
            "is_accepting_state",
            [](const FiniteAutomaton &self, const py::tuple &py_state) {
                return self.is_accepting_state(pybind_helper::state_from_python(py_state));
            },
            py::arg("state"))
        .def(
            "transitions_from",
            [](FiniteAutomaton &self, const std::set<py::tuple> &py_states) {
                auto result = self.transitions_from(pybind_helper::state_set_from_python(py_states));
                std::vector<std::pair<Minterm, py::tuple>> py_result;
                py_result.reserve(result.size());
                for (auto &[minterm, state] : result) {
                    py_result.emplace_back(std::move(minterm), pybind_helper::state_to_python(state));
                }
                return py_result;
            },
            py::arg("states"))
        .def(
            "num_trapped",
            [](const FiniteAutomaton &self, const py::tuple &py_state) {
                return self.num_trapped(pybind_helper::state_from_python(py_state));
            },
            py::arg("state"));

    py::class_<PredicateConfiguration>(model_checking, "PredicateConfiguration")
        .def(py::init<>())
        .def_readwrite("ego_length", &PredicateConfiguration::ego_length)
        .def_readwrite("ego_width", &PredicateConfiguration::ego_width)
        .def_readwrite("ego_reaction_time", &PredicateConfiguration::ego_reaction_time)
        .def_readwrite("ego_deceleration", &PredicateConfiguration::ego_deceleration);
}
