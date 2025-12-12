"""
Scipt containing methods used for extracting relevant information from cr.ReachGraph and converting into a format for learning
    Currently the method save_conncomp_graph_as_dataframe is used
Created on 13.10.25
by: Joakim Vik Haukedal
"""

import pandas as pd
import tqdm

from utils import config


def generate_demonstrations(agent, mdp, n_trajectories, jitter=0, seed=0, full_coverage: bool = False):
    """
    Called IRL_main to generate demonstrations for the agent
    nb: not commented
    :param agent:
    :param mdp:
    :param n_trajectories:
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

        done = False
        while not done:
            action = agent.act(state, jitter=jitter).item()
            trajectory.append((state, action))
            state, reward, terminated, truncated, info = mdp.step(action)

            done = terminated or truncated

        trajectory.append((state, mdp.n_actions - 1))  # Add the terminal state-action

        demonstrations.append(trajectory)

    return demonstrations


def save_conncomp_graph_as_dataframe(component_graph, driving_corridors, scenario_name=None, draw_plots=True):
    """
    Method to save/pickle connectedComponents graphs
        method is to be called after the complete connected component graph has been calculated by otf_extraction
    :param component_graph:
    :param driving_corridors:
    :param scenario_name:
    :param draw_plots:
    :return: None
    """
    verbose = config.verbose
    print("=====Saving the Connected Component Graph as CSV file=====")
    # map from ids in the reachability graph to vertices in the component graph
    reach_graph_ids_to_comp_graph_vertex = []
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
                reach_graph_ids_to_comp_graph_vertex.append([node_identifier, vertex])
                # TODO the assertion error with no reachnodes in conncomp originates here
                #   Due to using dictionaries. When a Reachnode belongs to multiple ConnComp, only the last ConnComp is saved

    # Dataframe setup
    reach_graph_dataframe = pd.DataFrame(reach_graph_ids_to_comp_graph_vertex, columns=["ReachNode_id", "ConnComp_id"])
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

    if verbose:
        print(reach_graph_dataframe)

    for i, corridor in enumerate(driving_corridors):
        if verbose:
            print(f"Driving corridor {i}")
        reach_graph_dataframe[f"Corridor_{i}"] = 0
        comp_graph_dataframe[f"Corridor_{i}"] = 0
        g = corridor.reach_graph
        for step in range(g.initial_step, g.final_step + 1):
            seen_vertices = set()
            nodes_in_comp = g.get_vertices_at_step(step)
            p_TotalArea_ConnComp = 0
            v_TotalArea_ConnComp = 0

            # Bounding boxes in lon / lat direction for p & v
            p_lon_min_bb = float("inf")  # minimal longitudinal position of all reachnodes
            p_lat_min_bb = float("inf")  # minimal lateral position of all reachnodes
            p_lon_max_bb = float("-inf")  # ... (you get it)
            p_lat_max_bb = float("-inf")
            v_lon_min_bb = float("inf")  # minimal longitudinal velocity of all reachnodes
            v_lat_min_bb = float("inf")  # ... (and so on)
            v_lon_max_bb = float("-inf")
            v_lat_max_bb = float("-inf")
            for vertex in g.get_vertices_at_step(step):  # Iterating over all ReachNodes at each timestep
                node_identifier, time_step, node = g[vertex]
                assert time_step == step
                comps_containing_node = reach_graph_dataframe.loc[
                    reach_graph_dataframe["ReachNode_id"] == node_identifier
                ]["ConnComp_id"]

                # ReachNode Computations (velocity and position, values and Bounding boxes)
                s = node.set
                p_lon_min = s.p_lon_min  # minimal longitudinal position
                p_lat_min = s.p_lat_min  # minimal lateral position
                p_lon_max = s.p_lon_max  # ... (you get it)
                p_lat_max = s.p_lat_max
                v_lon_min = s.v_lon_min  # minimal longitudinal velocity
                v_lat_min = s.v_lat_min  # ... (and so on)
                v_lon_max = s.v_lon_max
                v_lat_max = s.v_lat_max

                p_lon_min_bb = min(p_lon_min, p_lon_min_bb)
                p_lat_min_bb = min(p_lat_min, p_lat_min_bb)
                p_lon_max_bb = max(p_lon_max, p_lon_max_bb)
                p_lat_max_bb = max(p_lat_max, p_lat_max_bb)
                v_lon_min_bb = min(v_lon_min, v_lon_min_bb)
                v_lat_min_bb = min(v_lat_min, v_lat_min_bb)
                v_lon_max_bb = max(v_lon_max, v_lon_max_bb)
                v_lat_max_bb = max(v_lat_max, v_lat_max_bb)

                # Calculate the area of Reachnode, position and velocity.
                # Currently, the bounding box area around each Reachnode is used for deciding the expert trajectory
                p_lon = p_lon_max - p_lon_min
                p_lat = p_lat_max - p_lat_min
                v_lon = v_lon_max - v_lon_min
                v_lat = v_lat_max - v_lat_min
                p = p_lon * p_lat
                v = v_lon * v_lat
                p_TotalArea_ConnComp = p_TotalArea_ConnComp + p
                v_TotalArea_ConnComp = v_TotalArea_ConnComp + v

                for comp_vertex in comps_containing_node:
                    assert (
                        component_graph[comp_vertex][1] == step
                    )  # checking if timestep in the vertex/conncomp is equal
                    seen_vertices.add(comp_vertex)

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

                    if verbose:
                        print(
                            f"Reach node {node_identifier} at step {time_step} belongs to component graph vertex {comp_vertex} (position interval: [{p_lon_min=:.2f}, {p_lat_min=:.2f}] to [{p_lon_max=:.2f}, {p_lat_max=:.2f}], velocity interval: [{v_lon_min=:.2f}, {v_lat_min=:.2f}] to [{v_lon_max=:.2f}, {v_lat_max=:.2f}])"
                        )
            # assert (
            #     len(seen_vertices) == 1
            # ), f"All reach graph nodes at a step in a driving corridor belong to the same connected component\n{seen_vertices}"
            # if len(seen_vertices) == 1:
            #     print(
            #         f"All reach graph nodes at step {step} in a driving corridor belong to the same connected component\n{seen_vertices}"
            #     )
            if len(seen_vertices) == 0:
                print("No reachnodes in ConnComp")

            # Calculate bounding box area for p & v
            p_lon_bb = p_lon_max_bb - p_lon_min_bb
            p_lat_bb = p_lat_max_bb - p_lat_min_bb
            v_lon_bb = v_lon_max_bb - v_lon_min_bb
            v_lat_bb = v_lat_max_bb - v_lat_min_bb
            p_area_bb = p_lon_bb * p_lat_bb
            v_area_bb = v_lon_bb * v_lat_bb

            for (
                comp_vertex
            ) in comps_containing_node:  # Iterating over all ConnComps that a ReachNode belongs to at each timestep
                # Add Reachnode information. i.e. how many reachnodes and which are they in a Connected component
                if verbose:
                    print(
                        f"Reach nodes in driving corridor {i}: {len(nodes_in_comp)}. ConnComp {comp_vertex}: {nodes_in_comp}"
                    )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "Num_nodes"] = len(
                    nodes_in_comp
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "Nodes_in_comp"] = str(
                    nodes_in_comp
                )
                # Add position and velocity summed up area information
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "p_area"] = (
                    p_TotalArea_ConnComp
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "v_area"] = (
                    v_TotalArea_ConnComp
                )

                # Add bounding box corners and total area to ConnectedComponentGraph DataFrame
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "p_lon_max_bb"] = (
                    p_lon_max_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "p_lon_min_bb"] = (
                    p_lon_min_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "p_lat_max_bb"] = (
                    p_lat_max_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "p_lat_min_bb"] = (
                    p_lat_min_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "p_area_bb"] = p_area_bb
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "v_lon_max_bb"] = (
                    v_lon_max_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "v_lon_min_bb"] = (
                    v_lon_min_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "v_lat_max_bb"] = (
                    v_lat_max_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "v_lat_min_bb"] = (
                    v_lat_min_bb
                )
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, "v_area_bb"] = v_area_bb

                # Add one-hot encoding for driving coridors
                comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == comp_vertex, f"Corridor_{i}"] = 1

    reach_graph_dataframe.infer_objects()
    comp_graph_dataframe.infer_objects()

    ex_traj = decide_expert_trajectory(comp_graph_dataframe)  # Decide the expert trajectory

    if verbose:
        print(f"*** {ex_traj} is chosen as the expert trajectory (driving corridor)")
        print("*****" * 6, "Reach Graph", "*****" * 6)
        print(reach_graph_dataframe.info())
        print("*****" * 6, "Component Graph", "*****" * 6)
        print(comp_graph_dataframe.info())

    if draw_plots or config.draw_plots:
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
        if scenario_name is not None:
            # Assuming that the scenario name is unique for each run, computation time is therefore not needed
            reach_graph_dataframe.to_csv(f"{config.folder_path_DF_csv}{scenario_name}_ReachGraph.csv", index=False)
            comp_graph_dataframe.to_csv(f"{config.folder_path_DF_csv}{scenario_name}_ConnCompGraph.csv", index=False)
        else:
            reach_graph_dataframe.to_csv(
                f"{config.folder_path_DF_csv}{config.time_at_computation}_ReachGraph.csv", index=False
            )
            comp_graph_dataframe.to_csv(
                f"{config.folder_path_DF_csv}{config.time_at_computation}_ConnCompGraph.csv", index=False
            )


def decide_expert_trajectory(df):
    """
    Determines the expert driving corridor as the driving corridor with the largest total BB area (position + velocity)
    Expects driving corridor columns to be of the form: f"Corridor_{i}"
    Adds the column "Expert_trajectory" with one-hot encoding if the Connected Component belongs to the expert trajectory
    NB: The area of the BoundingBox around the ReachNodes is used when determining the expert trajectory, not the sum of ReachNode Areas
    TODO: reduce computations by not summing lists so many times
    :param df:
    :return:
    """
    print("=====Deciding the expert trajectory of the Connected Component Graph=====")
    verbose = config.verbose
    if "Expert_trajectory" not in df.columns:
        df["Expert_trajectory"] = 0

        corridor_columns = [col for col in df.columns if "Corridor" in col]
        sum_total_area_corridor = 0
        sum_total_area_bb_corridor = 0
        corridor_current_max_area = None
        corridor_current_max_area_bb = None
        for corridor in corridor_columns:
            if verbose:
                print(f"\tCurrently checking area of {corridor}")
            pos_areas = [p_area for p_area in df.loc[df[corridor] == 1, "p_area"]]
            vel_areas = [v_area for v_area in df.loc[df[corridor] == 1, "v_area"]]
            tot_areas = pos_areas + vel_areas

            pos_areas_bb = [p_area_bb for p_area_bb in df.loc[df[corridor] == 1, "p_area_bb"]]
            vel_areas_bb = [v_area_bb for v_area_bb in df.loc[df[corridor] == 1, "v_area_bb"]]
            tot_areas_bb = pos_areas_bb + vel_areas_bb

            if (sum(tot_areas) > sum_total_area_corridor) and (sum(tot_areas_bb) > sum_total_area_bb_corridor):
                # New corridor has a larger area in both cases
                if verbose:
                    print(f"\tCorridor {corridor} has a larger area than {corridor_current_max_area}")
                sum_tot_area_corridor = sum(tot_areas)
                sum_total_area_bb_corridor = sum(tot_areas_bb)
                corridor_current_max_area = corridor
                corridor_current_max_area_bb = corridor

            elif (sum(tot_areas) > sum_total_area_corridor) and (sum(tot_areas_bb) < sum_total_area_bb_corridor):
                # New corridor has a larger total Reachnode area, but smaller BoundingBox area
                print(
                    f"Discrepancy!!! The corridor {corridor} has a larger area than {corridor_current_max_area} when summing up the area of the ReachNodes, but not when building a bounding box around the ReachNodes"
                )
                print(
                    "\tThe area of the BoundingBox around the ReachNodes is used when determining the expert trajectory."
                    f"\n\tTherefore {corridor_current_max_area} remains as the expert trajectory."
                )
                sum_tot_area_corridor = sum(tot_areas)  # not used when deciding Expert trajectory
                corridor_current_max_area = corridor  # not used when deciding Expert trajectory
            elif (sum(tot_areas) < sum_total_area_corridor) and (sum(tot_areas_bb) > sum_total_area_bb_corridor):
                # New corridor has a smaller total Reachnode area, but larger BoundingBox area. This impact the expert trajectory choise
                print(
                    f"Discrepancy!!! The corridor {corridor} has a larger area than {corridor_current_max_area} when building a bounding box around the ReachNodes but not when summing up the area of the ReachNodes"
                )
                print(
                    "The area of the BoundingBox around the ReachNodes is used when determining the expert trajectory,"
                )
                sum_total_area_bb_corridor = sum(tot_areas_bb)
                corridor_current_max_area_bb = corridor

            elif sum(tot_areas) == sum_tot_area_corridor:  # unlikely but possible
                print(
                    f"The Corridors {corridor_current_max_area} and {corridor} have the same total ReachNode area, this does not impact the choice of expert trajectory"
                )
            elif sum(tot_areas_bb) == sum_total_area_bb_corridor:  # unlikely but possible
                print(
                    f"The Corridors {corridor_current_max_area} and {corridor} have the same total Bounding box area, {corridor_current_max_area} is chosen as the expert trajectory"
                )
            else:
                if verbose:
                    print(f"\tCorridor {corridor} has a smaller area than {corridor_current_max_area}")

        # Set the corridor with the largest total bounding box area as the expert trajectory
        df.loc[df[corridor_current_max_area_bb] == 1, "Expert_trajectory"] = 1

        return corridor_current_max_area
