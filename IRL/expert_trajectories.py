"""
Scipt containing methods used for extracting relevant information from cr.ReachGraph and converting into a format for learning
    Currently the method save_conncomp_graph_as_dataframe is used
Created on 13.10.25
by: Joakim Vik Haukedal
"""

import pickle

import pandas as pd
import tqdm

from utils import config


def generate_demonstrations(agent, mdp, n_trajectories, n_steps, jitter=0, seed=0, full_coverage: bool = False):
    """
    TODO: exchange with my expert demontrations from file or generate them from otf_extraction
        nb currenlty handled by cr_mdp._decide_expert_trajectory
    :param agent:
    :param mdp:
    :param n_trajectories:
    :param n_steps:
    :param jitter:
    :param seed:
    :param full_coverage:
    :return:
    """
    mdp.action_space.seed(seed)
    mdp.observation_space.seed(seed)

    if full_coverage:
        n_trajectories = mdp.n_states

    demonstrations = []
    for i in tqdm.tqdm(range(n_trajectories)):
        trajectory = []

        # overrided_state = i if full_coverage else None
        state, _ = mdp.reset(seed=seed)

        # done = False
        # while not done:
        for i in range(n_steps):
            action = agent.act(state, jitter=jitter).item()
            trajectory.append((state, action))
            state, reward, terminated, truncated, info = mdp.step(action)

            # done = terminated or truncated

        # trajectory.append((state, mdp.n_actions - 1))  # Add the terminal state-action

        demonstrations.append(trajectory)

    return demonstrations


def save_conncomp_graph_as_pickle(connCompGraph, corridors, filename_Graph=None, filename_Corridors=None):
    """
    Method to picke Connected Components Graph and driving corridors
    NB: currenlty unable to pickle...
        TypeError: cannot pickle 'cr_reach_flow.cr_reach_flow_core.graphs.DynamicComponentGraph' object
    :param connCompGraph:
    :param corridors:
    :param filename_Graph:
    :param filename_Corridors:
    :return:
    """
    if filename_Graph is None:
        filename_Graph = f"{config.time_at_computation}_ConnCompGraph.pkl"
    if filename_Corridors is None:
        filename_Corridors = f"{config.time_at_computation}_DrivingCorridorsList.pkl"

    folderpath = config.folder_path_pickle_ConnCompGraph

    with open(f"{folderpath}{filename_Graph}", "wb") as file:
        pickle.dump(connCompGraph, file)

    with open(f"{folderpath}{filename_Corridors}", "wb") as file:
        pickle.dump(corridors, file)


def save_conncomp_graph_as_dataframe(component_graph, driving_corridors, draw_plots=True):
    """
    Method to save/pickle connectedComponents graphs
        method is to be called after the complete connected component graph has been calculated by otf_extraction
    :param component_graph:
    :param driving_corridors:
    :param draw_plots:
    :return: None
    """
    print("=====Saving the Connected Component Graph=====")
    # map from ids in the reachability graph to vertices in the component graph
    reach_graph_ids_to_comp_graph_vertex = {}
    comp_graph_vertex_and_successors = {}
    comp_graph_vertex_and_predecessor = {}
    comp_graph_Vertex_and_timestep = {}
    for step in range(component_graph.initial_step, component_graph.final_step + 1):
        for vertex in component_graph.get_vertices_at_step(step):
            _, _, conn_comp = component_graph[vertex]
            comp_graph_vertex_and_successors[vertex] = component_graph.get_successors(vertex)
            comp_graph_vertex_and_predecessor[vertex] = component_graph.get_predecessors(vertex)
            comp_graph_Vertex_and_timestep[vertex] = step
            for reach_vertex in conn_comp:
                node_identifier, time_step, node = component_graph.reach_graph[reach_vertex]
                assert time_step == step
                reach_graph_ids_to_comp_graph_vertex[node_identifier] = vertex

    # Dataframe setup
    reach_graph_dataframe = pd.DataFrame(
        reach_graph_ids_to_comp_graph_vertex.items(), columns=["ReachNode_id", "ConnComp_id"]
    )
    comp_graph_dataframe = pd.DataFrame(comp_graph_Vertex_and_timestep.items(), columns=["ConnComp_id", "Timestep"])
    for (
        vertex
    ) in comp_graph_vertex_and_successors.keys():  # Has the same vertices as "comp_graph_vertex_and_predecessor"
        reach_graph_dataframe.loc[reach_graph_dataframe["ConnComp_id"] == vertex, "Successor"] = str(
            comp_graph_vertex_and_successors[vertex]
        )
        reach_graph_dataframe.loc[reach_graph_dataframe["ConnComp_id"] == vertex, "Predecessor"] = str(
            comp_graph_vertex_and_predecessor[vertex]
        )
        comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == vertex, "Successor"] = str(
            comp_graph_vertex_and_successors[vertex]
        )
        comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == vertex, "Predecessor"] = str(
            comp_graph_vertex_and_predecessor[vertex]
        )

    node_info_used_in_training = [
        "p_lon_min",
        "p_lat_min",
        "p_lon_max",
        "p_lat_max",
        "v_lon_min",
        "v_lat_min",
        "v_lon_max",
        "v_lat_max",
    ]
    for info_column in node_info_used_in_training:
        reach_graph_dataframe[info_column] = None
    reach_graph_dataframe["Timestep"] = None

    if config.verbose:
        print(reach_graph_dataframe)

    for i, corridor in enumerate(driving_corridors):
        print(f"Driving corridor {i}")
        reach_graph_dataframe[f"Corridor_{i}"] = 0
        comp_graph_dataframe[f"Corridor_{i}"] = 0
        g = corridor.reach_graph
        for step in range(g.initial_step, g.final_step + 1):
            seen_vertices = set()
            nodes_in_comp = []
            p_TotalArea_ConnComp = 0
            v_TotalArea_ConnComp = 0
            for vertex in g.get_vertices_at_step(step):
                node_identifier, time_step, node = g[vertex]
                assert time_step == step
                comp_vertex = reach_graph_ids_to_comp_graph_vertex[node_identifier]
                seen_vertices.add(comp_vertex)
                nodes_in_comp.append(node_identifier)
                assert component_graph[comp_vertex][1] == step  # checking if timestep in the vertex/conncomp is equal
                s = node.set
                p_lon_min = s.p_lon_min  # minimal longitudinal position
                p_lat_min = s.p_lat_min  # minimal lateral position
                p_lon_max = s.p_lon_max  # ... (you get it)
                p_lat_max = s.p_lat_max
                v_lon_min = s.v_lon_min  # minimal longitudinal velocity
                v_lat_min = s.v_lat_min  # ... (and so on)
                v_lon_max = s.v_lon_max
                v_lat_max = s.v_lat_max

                # Calculate area of Reachnode, position and velocity. Currently the sum of areas is used as total, TODO change to convex hull
                p_lon = p_lon_max - p_lon_min
                p_lat = p_lat_max - p_lat_min
                v_lon = v_lon_max - v_lon_min
                v_lat = v_lat_max - v_lat_min
                p = p_lon * p_lat
                v = v_lon * v_lat
                p_TotalArea_ConnComp = p_TotalArea_ConnComp + p
                v_TotalArea_ConnComp = v_TotalArea_ConnComp + v

                # Update the row where ReachNode_id matches node_identifier with node info (position and velocity)
                mask = (reach_graph_dataframe["ReachNode_id"] == node_identifier) & (
                    reach_graph_dataframe["ConnComp_id"] == comp_vertex
                )
                reach_graph_dataframe.loc[mask, node_info_used_in_training] = [
                    p_lon_min,
                    p_lat_min,
                    p_lon_max,
                    p_lat_max,
                    v_lon_min,
                    v_lat_min,
                    v_lon_max,
                    v_lat_max,
                ]

                # Update Corridor and timestep information
                reach_graph_dataframe.loc[mask, f"Corridor_{i}"] = 1  # Simple one-hot encoding
                reach_graph_dataframe.loc[mask, "Timestep"] = step

                if config.verbose:
                    print(
                        f"Reach node {node_identifier} at step {time_step} belongs to component graph vertex {comp_vertex} (position interval: [{p_lon_min=:.2f}, {p_lat_min=:.2f}] to [{p_lon_max=:.2f}, {p_lat_max=:.2f}], velocity interval: [{v_lon_min=:.2f}, {v_lat_min=:.2f}] to [{v_lon_max=:.2f}, {v_lat_max=:.2f}])"
                    )
            assert (
                len(seen_vertices) == 1
            ), "All reach graph nodes at a step in a driving corridor belong to the same connected component"

            # Add corridor, position and velocity information
            comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, f"Corridor_{i}"] = 1
            comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "Postion_area"] = (
                p_TotalArea_ConnComp
            )
            comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "Velocity_area"] = (
                v_TotalArea_ConnComp
            )
            print(f"len(set): {len(seen_vertices)}, len(list): {len(nodes_in_comp)}, list: {nodes_in_comp}")
            comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "Num_nodes"] = len(
                nodes_in_comp
            )  # TODO: bug leaving this at 1 regardless of number of reachnodes in a connected component
            comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "Nodes_in_comp"] = str(
                nodes_in_comp
            )

            reach_graph_dataframe.infer_objects()
    comp_graph_dataframe.infer_objects()
    if config.verbose:
        print("*****" * 6, "Reach Graph", "*****" * 6)
        print(reach_graph_dataframe.info())
        print("*****" * 6, "Component Graph", "*****" * 6)
        print(comp_graph_dataframe.info())

    if draw_plots or config.draw_plots and 0:
        # NB: Not working, not prioritized
        # # Plotting the graphs for understanding
        # sns.scatterplot(
        #     y=reach_graph_dataframe["ReachNode_id"],
        #     x=reach_graph_dataframe["Timestep"],
        #     hue=reach_graph_dataframe["Corridor_id"],
        # )
        # sns.scatterplot(
        #     y=reach_graph_dataframe["ConnComp_id"],
        #     x=reach_graph_dataframe["Timestep"],
        #     hue=reach_graph_dataframe["Corridor_id"],
        #     marker="X",
        # )
        # plt.show()
        pass
    if config.store_DF_csv:
        reach_graph_dataframe.to_csv(
            f"{config.folder_path_DF_csv}{config.time_at_computation}_ReachGraph.csv", index=False
        )
        comp_graph_dataframe.to_csv(
            f"{config.folder_path_DF_csv}{config.time_at_computation}_ConnCompGraph.csv", index=False
        )
