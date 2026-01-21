#include "pybind_model_checking.hpp"

#include "../helper/automaton_states.hpp"

#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/model_checking/predicates/predicate_config.hpp"

#include <nanobind/stl/set.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_set.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nanobind::literals;
using namespace reach_flow::model_checking;

using predicates::PredicateConfiguration;

void export_model_checking(nb::module_ &module) {
    const auto model_checking = module.def_submodule("model_checking", "Classes related to LTLf model checking.");

    nb::class_<FiniteAutomaton>(model_checking, "FiniteAutomaton")
        .def(nb::init<const std::vector<std::string> &, bool, int>(), "ltlf_formulas"_a, "complete"_a = false,
             "mode"_a = 0)
        .def_prop_ro("initial_state",
                     [](const FiniteAutomaton &self) { return pybind_helper::state_to_python(self.initial_state()); })
        .def(
            "is_accepting_state",
            [](const FiniteAutomaton &self, const nb::tuple &py_state) {
                return self.is_accepting_state(pybind_helper::state_from_python(py_state));
            },
            "state"_a)
        .def(
            "transitions_from",
            [](FiniteAutomaton &self, const std::set<nb::tuple> &py_states) {
                auto result = self.transitions_from(pybind_helper::state_set_from_python(py_states));
                std::vector<std::pair<Minterm, nb::tuple>> py_result;
                py_result.reserve(result.size());
                for (auto &[minterm, state] : result) {
                    py_result.emplace_back(std::move(minterm), pybind_helper::state_to_python(state));
                }
                return py_result;
            },
            "states"_a)
        .def(
            "num_trapped",
            [](const FiniteAutomaton &self, const nb::tuple &py_state) {
                return self.num_trapped(pybind_helper::state_from_python(py_state));
            },
            "state"_a);

    nb::class_<PredicateConfiguration>(model_checking, "PredicateConfiguration")
        .def(nb::init<>())
        .def_rw("ego_length", &PredicateConfiguration::ego_length)
        .def_rw("ego_width", &PredicateConfiguration::ego_width)
        .def_rw("ego_reaction_time", &PredicateConfiguration::ego_reaction_time)
        .def_rw("ego_deceleration", &PredicateConfiguration::ego_deceleration)
        .def_rw("v_so", &PredicateConfiguration::v_so)
        .def_rw("v_err", &PredicateConfiguration::v_err)
        .def_rw("route_lanelet_ids", &PredicateConfiguration::route_lanelet_ids);
}
