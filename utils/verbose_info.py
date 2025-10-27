"""
Script to keep methods for printing additional information
Created on 22.10.25
by: jokkus
"""

# import matplotlib.pyplot as plt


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
        print(f"\t===Timestep===    {step}:")
        nodes = graph.get_nodes_at_step(step)
        print(f"\t\t Nodes:           {nodes}", {type(nodes)})
        print(f"\t\t Vertices:        {graph.get_vertices_at_step(step)}")

        for node_set in nodes:
            print(f"\t\t set: {node_set}, {type(node_set)}")
            print(f"{dir(node_set)}")
            if isinstance(node_set, set):
                for node in node_set:
                    xaxis_timesteps.append(step)
                    yaxis_nodes.append(node)
                    print(f"\t\t Node: {node},  {type(node)}")
                    # try:
                    #     print(f"\t\t\t predecessor: {graph.get_predecessors(node)}")
                    #     node_successor = graph.get_successors(node)
                    #     print(f"\t\t\t successors: {node_successor}")
                    #     pass
                    # except Exception as e:
                    #     print(f"\t\t\t not a successor: {e}")
                    # print(f"\t {type(node)} - {dir(node)}")
            else:
                print("\t\t==CR objects ==")
                print(f"\t\t{node_set.set}, {type(node_set.set)}")
                print(f"\t\t{dir(node_set.set)}")
                print(f"\t\tAutomaton states: {node_set.current_automaton_states}")
                try:
                    for node in node_set.set:
                        xaxis_timesteps.append(step)
                        yaxis_nodes.append(node)
                        print(f"\t\t Node: {node}")

                        # print(f"\t\t\t predecessor: {graph.get_predecessors(node)}")
                        # node_successor = graph.get_successors(node)
                        # print(f"\t\t\t successors: {node_successor}")
                        pass
                except Exception as e:
                    print(f"{e}")
                    # print(f"\t {type(node)} - {dir(node)}")
    if False:
        print("====Additional Info====")
        print(f"\t Nodes   -  {type(nodes)}  -  {dir(nodes)}")
        print(f"\t Nodeset -  {type(node_set)}  -  {dir(node_set)}")
        print(f"\t Node    -  {type(node)}  -  {dir(node)}")

    # ***** Plotting the nodes per timestep *****
    # plt.scatter(xaxis_timesteps, yaxis_nodes)
    # plt.title(f"{graph}", fontsize=8)
    # plt.tight_layout()
    # plt.show()


def print_corridor_info(corridor):
    print("====Corridor Info====")
    print(dir(corridor))
    corridor_graph = corridor.reach_graph
    print_graph_info(corridor_graph)
    pass


def map_reachgraph_componentgraph(component_graph, driving_corridors):
    """
    Written by Florian Lercher on 22.10.25, copied here on 27.10.25 by Joakim Vik Haukedal
    :return:
    """
    # map from ids in the reachability graph to vertices in the component graph
    reach_graph_ids_to_comp_graph_vertex = {}
    for step in range(component_graph.initial_step, component_graph.final_step + 1):
        for vertex in component_graph.get_vertices_at_step(step):
            _, _, conn_comp = component_graph[vertex]
            for reach_vertex in conn_comp:
                identifier, time_step, node = component_graph.reach_graph[reach_vertex]
                assert time_step == step
                reach_graph_ids_to_comp_graph_vertex[identifier] = vertex

    for i, corridor in enumerate(driving_corridors):
        print(f"Driving corridor {i}")
        g = corridor.reach_graph
        for step in range(g.initial_step, g.final_step + 1):
            seen_vertices = set()
            for vertex in g.get_vertices_at_step(step):
                identifier, time_step, node = g[vertex]
                assert time_step == step
                comp_vertex = reach_graph_ids_to_comp_graph_vertex[identifier]
                seen_vertices.add(comp_vertex)
                assert component_graph[comp_vertex][1] == step
                s = node.set
                p_lon_min = s.p_lon_min  # minimal longitudinal position
                p_lat_min = s.p_lat_min  # minimal lateral position
                p_lon_max = s.p_lon_max  # ... (you get it)
                p_lat_max = s.p_lat_max
                v_lon_min = s.v_lon_min  # minimal longitudinal velocity
                v_lat_min = s.v_lat_min  # ... (and so on)
                v_lon_max = s.v_lon_max
                v_lat_max = s.v_lat_max
                print(
                    f"Reach node {identifier} at step {time_step} belongs to component graph vertex {comp_vertex} (position interval: [{p_lon_min=:.2f}, {p_lat_min=:.2f}] to [{p_lon_max=:.2f}, {p_lat_max=:.2f}], velocity interval: [{v_lon_min=:.2f}, {v_lat_min=:.2f}] to [{v_lon_max=:.2f}, {v_lat_max=:.2f}])"
                )
            assert (
                len(seen_vertices) == 1
            ), "All reach graph nodes at a step in a driving corridor belong to the same connected component"
