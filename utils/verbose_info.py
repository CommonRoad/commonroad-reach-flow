"""
Script to keep methods for printing additional information
Created on 22.10.25
by: jokkus
"""

import matplotlib.pyplot as plt


def print_cost_info(conn_comp, time_step, cost, node_area, lat_range, lon_range, conn_comp_area):
    print(f"==== time step {time_step} ====")
    print(f"\tLength of CC:                 {len(conn_comp)}")
    print(f"\tCost                          {cost}")
    for node in conn_comp:
        print(f"\tReach node at position:   {node.set.position_rectangle.bounds}")
        print(f"\tNode area:                {node_area}")
        print(f"\t \t lat:                  {lat_range}")
        print(f"\t \t lon:                  {lon_range}")
        print(f"\tNode parents:             {node.parent_ids}")

        print(f"\tAutomaton states:         {node.current_automaton_states}")
    print(f"Component area: {conn_comp_area}")


def print_graph_info(graph):
    print("====Graph Info====")
    print(graph)
    print(dir(graph))

    xaxis_timesteps = []
    yaxis_nodes = []
    for step in range(graph.final_step + 1):
        print(f"\t===Step===        {step}:")
        nodes = graph.get_nodes_at_step(step)
        print(f"\t\t Nodes:           {nodes}")
        print(f"\t\t Vertices:        {graph.get_vertices_at_step(step)}")

        for set in nodes:
            print(f"\t\t set: {set}, {type(set)}")
            # print(f"\t {type(set)} - {dir(set)}")
            for node in set:
                xaxis_timesteps.append(step)
                yaxis_nodes.append(node)
                # print(f"\t\t Node: {node}")
                try:
                    # print(f"\t\t\t predecessor: {graph.get_predecessors(node)}")
                    # node_successor = graph.get_successors(node)
                    # print(f"\t\t\t successors: {node_successor}")
                    pass
                except Exception as e:
                    print(f"\t\t\t not a successor: {e}")
                # print(f"\t {type(node)} - {dir(node)}")
        # print(f"{type(nodes)} - {dir(nodes)}")
    # print(f"\t predecessors:        {graph.num_predecessors(12)}")
    # print(f"\t successors:        {graph.num_successors(12)}")
    plt.scatter(xaxis_timesteps, yaxis_nodes)
    plt.title(f"{graph}", fontsize=8)
    plt.tight_layout()
    plt.show()


def print_corridor_info(corridor):
    print("====Corridor Info====")
    print(dir(corridor))
    corridor_graph = corridor.reach_graph
    print_graph_info(corridor_graph)
    pass
