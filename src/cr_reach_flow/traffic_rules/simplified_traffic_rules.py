from collections import defaultdict
from typing import DefaultDict, List, Tuple

from cr_reach_flow.cr_reach_flow_core.driving_corridor import DynamicDrivingCorridor
from cr_reach_flow.cr_reach_flow_core.model_checking import FiniteAutomaton

def get_simplified_traffic_rules(automaton: FiniteAutomaton, corridor: DynamicDrivingCorridor) -> List[Tuple]:
    """
    Extract simplified traffic rules from driving corridor for each time step

    :param automaton: Finite Automata obtained from model
    :param corridor: Dynamic Driving corridor
    :return: A list of tuples with simplified traffic rules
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
            next_state = list(states)[0][0]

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
