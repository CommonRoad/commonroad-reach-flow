from collections import defaultdict
from typing import DefaultDict, List, Tuple

from ltl_augmentation import Formula

from cr_reach_flow.cr_reach_flow_core.driving_corridor import DynamicDrivingCorridor
from cr_reach_flow.cr_reach_flow_core.model_checking import FiniteAutomaton


def get_simplified_traffic_rules(automaton: FiniteAutomaton, corridor: DynamicDrivingCorridor) -> List[Tuple]:
    """
    Extracts simplified traffic rules from driving corridor.

    :param automaton: Finite Automaton obtained from the model.
    :param corridor: Dynamic Driving corridor.
    :return: A list of tuples with simplified traffic rules.
    """
    simplified_rules: List[Tuple] = list(tuple())
    graph = corridor.reach_graph

    initial_state = automaton.initial_state
    initial_transition = automaton.transitions_from({tuple(initial_state)})

    # transitions are stored as list of sets, so that disjunction rules can be identified
    dict_next_transition: DefaultDict[int, list] = defaultdict(list)
    for init in initial_transition:
        dict_next_transition[init[1][0]].append(init[0])

    current_state = initial_state

    for step in range(graph.initial_step, graph.final_step + 1):
        nodes = graph.get_nodes_at_step(step)
        for node in nodes:
            states = node.current_automaton_states
            next_state = next(iter(states))[0]

            if next_state in dict_next_transition.keys():
                next_transition = automaton.transitions_from(states)
                simplified_rules += [(current_state, dict_next_transition[next_state])]
                current_state = next_state

                # clearing the list just for next transitions
                for next_t in next_transition:
                    dict_next_transition[next_t[1][0]] = []

                for next_t in next_transition:
                    dict_next_transition[next_t[1][0]].append(next_t[0])

    return simplified_rules


def get_formula_from_rules(simplified_rules: List[Tuple]) -> Formula:
    """
    Converts simplified rules to LTL formula.

    :param simplified_rules: List of tuples with simplified rules.
    :return: LTL formula.
    """

    rule_next: List[Formula] = []
    idx: int = 0

    for base in simplified_rules:
        rule_conj: List[Formula] = []
        for base_set in base[1]:
            prop_list: List[Formula] = []
            for rule_str, sign in base_set:
                prop = format_string_to_proposition(rule_str)
                if sign:
                    prop = Formula.negation(prop)
                prop_list.append(prop)

            rule_conj.append(Formula.conjunction(prop_list))

        rule_disj = Formula.disjunction(rule_conj)
        rule_next.append(Formula.next(rule_disj, idx))
        idx += 1

    formula = Formula.conjunction(rule_next)
    return formula


def format_string_to_proposition(rule: str) -> Formula:
    """
    Formats rules to atomic proposition.

    :param rule: Traffic rule as string.
    :return: Atomic proposition of type Formula.
    """

    ap: Formula
    if "_V" in rule:
        rule_part = rule.split("_V")
        obs_id = str(int(rule_part[1]))
        if "Behind" in rule_part[0]:
            rule_part[0] = "InFrontOf"
        ap = Formula.ap(rule_part[0], obs_id)
    else:
        ap = Formula.ap(rule)
    return ap
