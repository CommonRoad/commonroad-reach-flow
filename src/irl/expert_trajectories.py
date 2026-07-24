"""
Scipt containing methods used for extracting relevant information from cr.ReachGraph and converting into a format for learning
    Currently the method save_conncomp_graph_as_dataframe is used
Created on 13.10.25
by: Joakim Vik Haukedal
"""

import json
import os
import time
from typing import Literal

import numpy as np
import pandas as pd
from commonroad.scenario.trajectory import Trajectory

from irl.utils import config


def _extract_polylines_from_lanelet_network(
    scenario, initial_position, sp=config.SP, sl=config.SL, dl=config.DL, ccs=None
):
    """
    Extract road network as spatial sequences of lane boundaries (polylines).

    Follows the reference paper approach:
    - Extract lane boundaries from all lanelets in the scenario
    - Sample each boundary uniformly into SP points
    - One-hot encode lane marking attributes (dashed/solid)
    - Select the SL nearest polylines to the initial ego state
    - Return tensor of shape SL × (2*SP + DL)

    :param scenario: CommonRoad scenario containing lanelet network
    :param initial_position: Initial position of ego vehicle [p_lon, p_lat] (curvilinear coords)
    :param sp: Number of points to sample per polyline
    :param sl: Number of nearest polylines to select
    :param dl: Dimension for one-hot encoded lane marking attributes
    :param ccs: Curvilinear coordinate system for coordinate conversion (optional)
    :return: Flattened numpy array representing the road network tensor, or None if no polylines found
    """
    try:
        lanelet_network = scenario.lanelet_network
        if lanelet_network is None or len(lanelet_network.lanelets) == 0:
            return None

        polylines_with_info = []  # List of (polyline, distance_to_ego, marking_type)

        # Extract polylines from each lanelet's boundaries
        for lanelet in lanelet_network.lanelets:
            # Get left and right boundaries
            left_vertices = lanelet.left_vertices
            right_vertices = lanelet.right_vertices

            # Get lane marking information
            left_marking = lanelet.line_marking_left_vertices.value
            right_marking = lanelet.line_marking_right_vertices.value

            for vertices, marking in [(left_vertices, left_marking), (right_vertices, right_marking)]:
                if vertices is None or len(vertices) < 2:
                    continue

                # Convert vertices to numpy array (Cartesian coordinates)
                polyline_cartesian = np.array(vertices)

                # Convert to curvilinear coordinates if CCS is provided
                if ccs is not None:
                    polyline_curvilinear = np.zeros_like(polyline_cartesian)
                    for i, point_cartesian in enumerate(polyline_cartesian):
                        try:
                            curv_coords = ccs.convert_to_curvilinear_coords(point_cartesian[0], point_cartesian[1])
                            polyline_curvilinear[i] = [curv_coords[0], curv_coords[1]]
                        except Exception:
                            # If conversion fails for a point, skip this polyline
                            if i == 0:
                                # Skip the entire polyline if first point fails
                                polyline_curvilinear = None
                                break
                    if polyline_curvilinear is None:
                        continue
                    polyline_to_sample = polyline_curvilinear
                else:
                    # Use Cartesian coordinates if no CCS provided
                    polyline_to_sample = polyline_cartesian

                # Uniformly sample the polyline to SP points
                sampled_polyline = _sample_polyline_uniformly(polyline_to_sample, sp)
                if sampled_polyline is None:
                    continue

                # Calculate distance from initial ego position to polyline start
                # Use Euclidean distance in curvilinear coordinates if CCS available, else Cartesian
                distance_to_ego = np.linalg.norm(sampled_polyline[0] - initial_position[:2])

                # Encode lane marking attribute (dashed vs solid)
                marking_encoding = _encode_lane_marking(marking, dl)

                polylines_with_info.append(
                    {"polyline": sampled_polyline, "distance": distance_to_ego, "marking": marking_encoding}
                )

        if not polylines_with_info:
            return None

        # Sort by distance and select SL nearest polylines
        polylines_with_info.sort(key=lambda x: x["distance"])
        polylines_with_info = polylines_with_info[:sl]

        # Pad with zeros if fewer than SL polylines found
        while len(polylines_with_info) < sl:
            empty_polyline = np.zeros((sp, 2))
            empty_marking = np.zeros(dl)
            polylines_with_info.append({"polyline": empty_polyline, "distance": np.inf, "marking": empty_marking})

        # keep coordinates and markings separate - later better for learning
        road_network = {"coordinates": np.zeros((sl, 2 * sp)), "markings": np.zeros((sl, dl))}

        for i, poly_info in enumerate(polylines_with_info):
            road_network["coordinates"][i] = poly_info["polyline"].flatten()
            road_network["markings"][i] = poly_info["marking"]

        return road_network

    except Exception as e:
        print(f"Error extracting polylines from lanelet network: {e}")
        return None


def _sample_polyline_uniformly(polyline, num_points):
    """
    Uniformly sample a polyline (sequence of vertices) into a fixed number of points.

    :param polyline: Numpy array of shape (N, 2) representing the polyline vertices
    :param num_points: Target number of points to sample
    :return: Numpy array of shape (num_points, 2), or None if sampling fails
    """
    try:
        if len(polyline) < 2:
            return None

        if len(polyline) == num_points:
            return polyline

        # Calculate cumulative distances along the polyline
        segments = np.diff(polyline, axis=0)  # Shape: (N-1, 2)
        segment_lengths = np.linalg.norm(segments, axis=1)
        cumulative_lengths = np.concatenate(([0], np.cumsum(segment_lengths)))
        total_length = cumulative_lengths[-1]

        if total_length == 0:
            return None

        # Define target distances for uniform sampling
        target_distances = np.linspace(0, total_length, num_points)

        # Interpolate vertices at target distances
        sampled_points = np.interp(target_distances, cumulative_lengths, polyline[:, 0])[:, np.newaxis]
        sampled_points = np.concatenate(
            [sampled_points, np.interp(target_distances, cumulative_lengths, polyline[:, 1])[:, np.newaxis]], axis=1
        )

        return sampled_points

    except Exception as e:
        print(f"Error sampling polyline uniformly: {e}")
        return None


def _encode_lane_marking(marking, num_features):
    """
    One-hot encode lane marking attributes.

    For now, supports dashed vs solid marking types.
    Can be extended to support more marking types up to num_features.

    :param marking: CommonRoad LaneMarking object
    :param num_features: Dimension of one-hot encoding (DL)
    :return: Numpy array of shape (num_features,) with one-hot encoding
    """
    encoding = np.zeros(num_features)

    try:
        if marking is None:
            # Unknown marking defaults to position 0
            encoding[0] = 1.0
        else:
            # Check marking type
            marking_type = str(marking)
            if "dashed" in marking_type.lower():
                encoding[1] = 1.0  # Position 1 for dashed
            elif "solid" in marking_type.lower():
                encoding[2] = 1.0  # Position 2 for solid
            else:
                # Other marking types or unknown
                encoding[0] = 1.0  # Position 0 for other/unknown
    except Exception as e:
        print(f"Error encoding lane marking: {e}")
        encoding[0] = 1.0  # Default to unknown

    return encoding


def generate_demonstrations(agent, mdp, n_trajectories, jitter=0, seed=0, full_coverage: bool = False):
    """
    Uses the expert agent to traverse the environment and generate (state, action) demonstrations
    Called by IRL_main to generate demonstrations for the expert
    :param agent: Expert agent used for generation
    :param mdp: The environment which is traversed
    :param n_trajectories: Number of trajectories / demonstrations to generate
    :param jitter: If there should be noise in expert demonstrations (recommend leaving as 0)
    :param seed: Seed for the generation
    :param full_coverage: If n_trajectories should equal the number of states in the environment.
    :return: List containing trajectories, each trajectory is composed of multiple (state, action) pairs
    """
    tic = time.perf_counter()
    mdp.action_space.seed(seed)
    mdp.observation_space.seed(seed)

    if full_coverage:
        n_trajectories = mdp.n_states

    demonstrations = []
    for i in range(n_trajectories):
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
    if config.verbose:
        toc = time.perf_counter()
        print(f"\n\tGenerated {n_trajectories} trajectories in {toc - tic:3f} seconds")
    return demonstrations


def save_conncomp_graph_as_dataframe(
    component_graph,
    driving_corridors,
    scenario_name=None,
    expert_trajectory_ground_truth: Trajectory = None,
    scenario=None,
    ccs=None,
):
    """
    Method to save connectedComponents graphs as Dataframes stored as CSV files
        method is to be called after the complete connected component graph has been calculated by otf_extraction
    The input for the IRL agent is also computed and stored in the CSV file.
    Road network information is included if scenario and CCS are provided.

    :param component_graph: The Connected Component Graph generated by otf_extraction
    :param driving_corridors: List of driving corridors generated by otf_extraction
    :param scenario_name: Name of the current scenario, used to save the CSV files
    :param expert_trajectory_ground_truth: Original trajectory of the expert vehicle from the scenario
    :param scenario: CommonRoad scenario containing lanelet network (optional, for road network extraction)
    :param ccs: Curvilinear coordinate system (optional, for coordinate conversions)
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

    # Dataframe setup
    reach_graph_dataframe = pd.DataFrame(reach_graph_ids_to_comp_graph_vertex, columns=["ReachNode_id", "ConnComp_id"])
    comp_graph_dataframe = pd.DataFrame(comp_graph_Vertex_and_timestep.items(), columns=["ConnComp_id", "Timestep"])
    for vertex in comp_graph_vertex_and_successors.keys():
        comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == vertex, "Successor"] = str(
            comp_graph_vertex_and_successors[vertex]
        )
        comp_graph_dataframe.loc[comp_graph_dataframe["ConnComp_id"] == vertex, "Predecessor"] = str(
            comp_graph_vertex_and_predecessor[vertex]
        )

    for r_vertex, _ in reach_graph_ids_to_comp_graph_vertex:
        reach_graph_dataframe.loc[reach_graph_dataframe["ReachNode_id"] == r_vertex, "Successor"] = str(
            component_graph.reach_graph.get_successors(r_vertex)
        )
        reach_graph_dataframe.loc[reach_graph_dataframe["ReachNode_id"] == r_vertex, "Predecessor"] = str(
            component_graph.reach_graph.get_predecessors(r_vertex)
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

    # Extract and add road network information if scenario is provided
    if scenario is not None and expert_trajectory_ground_truth is not None:
        print("=====Extracting road network information=====")
        # Get initial ego position from ground truth trajectory
        initial_state = expert_trajectory_ground_truth.state_list[0]
        initial_position = np.array(initial_state.position)  # Already in curvilinear coords

        # Extract road network as polylines (with CCS for coordinate conversion)
        road_network_tensor = _extract_polylines_from_lanelet_network(
            scenario, initial_position, sp=10, sl=128, dl=256, ccs=ccs
        )

        if road_network_tensor is not None:
            # Add road network column to comp_graph_dataframe
            comp_graph_dataframe["RoadNetwork"] = None
            serialized = json.dumps(
                {
                    "coordinates": road_network_tensor["coordinates"].tolist(),
                    "markings": road_network_tensor["markings"].tolist(),
                }
            )

            for idx in comp_graph_dataframe.index:
                comp_graph_dataframe.at[idx, "RoadNetwork"] = serialized

            print(
                f"Coordinates shape: {road_network_tensor['coordinates'].shape}, "
                f"Markings shape: {road_network_tensor['markings'].shape}"
            )
        else:
            print("Warning: Could not extract road network from scenario")
    elif scenario is None and expert_trajectory_ground_truth is not None:
        print("Warning: Scenario not provided. Road network information will not be extracted.")
    elif ccs is None and scenario is not None and expert_trajectory_ground_truth is not None:
        print(
            "Warning: Curvilinear coordinate system (CCS) not provided. Road network will be extracted in Cartesian coordinates."
        )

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
            all_comp_vertices = set()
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

                # add connectec components for later traversal
                for comp_vertex in comps_containing_node:
                    all_comp_vertices.add(comp_vertex)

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
            ) in all_comp_vertices:  # Iterating over all ConnComps that the ReachNodes from this timestep belong to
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

    ex_traj = decide_expert_trajectory(
        comp_graph_dataframe, heuristic=config.HEURISTIC, expert_trajectory_ground_truth=expert_trajectory_ground_truth
    )  # Decide the expert trajectory

    should_save = config.store_DF_csv
    if config.HEURISTIC == "trajectory":
        # Clean up dataframe if the expert trajectory is switching between driving corridors
        comp_graph_dataframe, should_save = _cleanup_expert_trajectory_outliers(comp_graph_dataframe, verbose=verbose)

    if verbose:
        print(f"*** {ex_traj} is chosen as the expert trajectory (driving corridor)")
        print("*****" * 6, "Reach Graph", "*****" * 6)
        print(reach_graph_dataframe.info())
        print("*****" * 6, "Component Graph", "*****" * 6)
        print(comp_graph_dataframe.info())

    if config.store_DF_csv and should_save:
        if scenario_name is not None:
            # check if folder exists and if not, create folder
            os.makedirs(config.folder_path_DF_csv, exist_ok=True)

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


def _calculate_distance_to_bounding_box(point, bbox_mins, bbox_maxs):
    """
    Calculate the minimum Euclidean distance from a point to a bounding box.

    :param point: Tuple/list of coordinates (e.g., (p_lon, p_lat, v_lon, v_lat))
    :param bbox_mins: Tuple/list of minimum values for each dimension
    :param bbox_maxs: Tuple/list of maximum values for each dimension
    :return: Distance from point to the closest point on the bounding box
    """
    distance_squared = 0.0
    for i, (p, p_min, p_max) in enumerate(zip(point, bbox_mins, bbox_maxs)):
        if p < p_min:
            distance_squared += (p_min - p) ** 2
        elif p > p_max:
            distance_squared += (p - p_max) ** 2
        # If p is within [p_min, p_max], no distance contribution in this dimension
    return distance_squared**0.5


def decide_expert_trajectory(
    df, heuristic: Literal["area", "trajectory"] = "area", expert_trajectory_ground_truth: Trajectory = None
):
    """
    Determines the expert driving corridor as the driving corridor with the largest total area (position + velocity),
        by building a bounding box around the ReachNodes belonging to each ConnectedComponent.
    Expects driving corridor columns to be of the form: f"Corridor_{i}"
    Adds the column "Expert_trajectory" with one-hot encoding if the Connected Component belongs to the expert trajectory
    NB: The area of the BoundingBox around the ReachNodes is used when determining the expert trajectory, not the sum of ReachNode Areas

    Note: When heuristic="trajectory", the expert_trajectory_ground_truth is expected to already be in curvilinear coordinates
    which is handled by the otf_extraction.py Runner class.

    :param df: DataFrame containing scenario information, including bounding box corner positions, and driving corridor
    :param heuristic: "area" or "trajectory" - use area heuristic or trajectory matching
    :param expert_trajectory_ground_truth: Original trajectory of the expert vehicle (in curvilinear coordinates)
    :return: A modified DataFrame appended with the column "Expert_trajectory"
    """
    print("=====Deciding the expert trajectory of the Connected Component Graph=====")
    verbose = config.verbose
    if heuristic == "area":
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
    elif heuristic == "trajectory":
        if not expert_trajectory_ground_truth:
            raise ValueError('No ground truth trajectory given to decide expert trajectories in mode "trajectory"')

        if "Expert_trajectory" not in df.columns:
            df["Expert_trajectory"] = 0
            df["Traj_Distance_to_Comp"] = float("inf")

            timesteps = df["Timestep"].unique()
            previous_corridors = set()  # Track the previous driving corridor(s) to avoid unnecessary switching
            corridor_columns = [col for col in df.columns if "Corridor" in col]

            for ts in timesteps:
                if verbose:
                    print(f"\tChecking expert corridor for Timestep {ts}")

                state_gt = expert_trajectory_ground_truth.state_at_time_step(ts)

                # Extract position and velocity from ground truth state
                try:
                    p_lon = state_gt.position[0]
                    p_lat = state_gt.position[1]
                    v_lon = state_gt.velocity
                    # v_lat may not be available, default to 0
                    v_lat = getattr(state_gt, "velocity_y", 0.0)
                except Exception:
                    print(
                        f"Ego vehicle has only trajectory of {len(expert_trajectory_ground_truth.state_list)} timesteps and we search for timestep {ts}."
                    )
                    continue

                state_point = (p_lon, p_lat, v_lon, v_lat)

                # Find corridor closest to the ground truth state
                # Get every connected component at this timestep
                df_at_ts = df[df["Timestep"] == (ts)]

                closest_distance = float("inf")
                candidates = []  # List of (component_id, distance, corridors_set) tuples

                for idx, row in df_at_ts.iterrows():
                    p_lon_min_bb = row["p_lon_min_bb"]
                    p_lon_max_bb = row["p_lon_max_bb"]
                    p_lat_min_bb = row["p_lat_min_bb"]
                    p_lat_max_bb = row["p_lat_max_bb"]
                    v_lon_min_bb = row["v_lon_min_bb"]
                    v_lon_max_bb = row["v_lon_max_bb"]
                    v_lat_min_bb = row["v_lat_min_bb"]
                    v_lat_max_bb = row["v_lat_max_bb"]

                    bbox_mins = (p_lon_min_bb, p_lat_min_bb, v_lon_min_bb, v_lat_min_bb)
                    bbox_maxs = (p_lon_max_bb, p_lat_max_bb, v_lon_max_bb, v_lat_max_bb)

                    # Calculate distance from state to this bounding box
                    distance = _calculate_distance_to_bounding_box(state_point, bbox_mins, bbox_maxs)

                    # set distance to trajectory for each component in df
                    df.loc[df["ConnComp_id"] == row["ConnComp_id"], "Traj_Distance_to_Comp"] = distance

                    # Determine which corridors this component belongs to
                    comp_corridors = set()
                    for corridor in corridor_columns:
                        if row[corridor] == 1:
                            comp_corridors.add(corridor)

                    candidates.append((row["ConnComp_id"], distance, comp_corridors))
                    if distance < closest_distance:
                        closest_distance = distance

                # Find all candidates with the minimum distance
                closest_candidates = [
                    (comp_id, corrs) for comp_id, dist, corrs in candidates if dist == closest_distance
                ]

                if not closest_candidates:
                    raise ValueError(f"No connected component found at timestep {ts}")

                # Tie-breaking: prefer candidates in the same driving corridor(s) as before, otherwise sort by ID for consistency
                best_candidate = None
                best_corridors = None

                if previous_corridors:
                    # Find candidates that share at least one corridor with the previous corridors
                    candidates_in_prev_corridor = [
                        (comp_id, corrs)
                        for comp_id, corrs in closest_candidates
                        if corrs & previous_corridors  # Set intersection: any shared corridor
                    ]

                    if candidates_in_prev_corridor:
                        # Choose the one with smallest ID from those in previous corridor
                        best_candidate, best_corridors = sorted(candidates_in_prev_corridor, key=lambda x: x[0])[0]

                # If no candidate shares a previous corridor, or no previous corridor exists, sort by ID
                if best_candidate is None:
                    best_candidate, best_corridors = sorted(closest_candidates, key=lambda x: x[0])[0]

                # Update previous corridors for next iteration
                previous_corridors = best_corridors

                # Set Expert_trajectory to 1 for the closest component
                df.loc[df["ConnComp_id"] == best_candidate, "Expert_trajectory"] = 1

                if verbose:
                    if len(closest_candidates) > 1:
                        corridors_str = ", ".join(sorted(best_corridors))
                        print(
                            f"\tConnected component {best_candidate} chosen for timestep {ts} (distance: {closest_distance:.4f}, {len(closest_candidates)} candidates with same distance, corridors: {corridors_str})"
                        )
                    else:
                        corridors_str = ", ".join(sorted(best_corridors))
                        print(
                            f"\tConnected component {best_candidate} chosen for timestep {ts} (distance: {closest_distance:.4f}, corridors: {corridors_str})"
                        )


def _cleanup_expert_trajectory_outliers(df, verbose=False, max_outliers=2):
    """
    Cleans up the expert trajectory by removing outliers when it switches between driving corridors.
    The expert always stays in the corridor with the most timesteps.

    :param df: DataFrame containing expert trajectory information with 'Expert_trajectory' column
    :param verbose: Whether to print verbose output
    :param max_outliers: Maximum acceptable number of outliers (removed points) to still use the scenario as training data
    :return: Tuple of (cleaned_df, should_save) - cleaned_df is the modified dataframe, should_save is a boolean indicating
             whether the dataframe should be saved (False if too many outliers)
    """
    print("=====Cleaning up expert trajectory outliers=====")

    # Get all expert trajectory rows
    expert_rows = df[df["Expert_trajectory"] == 1]
    total_expert_points = len(expert_rows)

    # Get all corridor columns
    corridor_columns = [col for col in df.columns if "Corridor" in col]

    # Count timesteps in each corridor for the expert trajectory
    corridor_timestep_counts = {}
    for corridor in corridor_columns:
        expert_in_corridor = df[(df["Expert_trajectory"] == 1) & (df[corridor] == 1)]
        corridor_timestep_counts[corridor] = len(expert_in_corridor)

    # Find the corridor with the most timesteps
    main_corridor = max(corridor_timestep_counts, key=corridor_timestep_counts.get)
    main_corridor_count = corridor_timestep_counts[main_corridor]

    if verbose:
        print("Expert trajectory timesteps per corridor:")
        for corridor, count in sorted(corridor_timestep_counts.items(), key=lambda x: x[1], reverse=True):
            print(f"\t{corridor}: {count} timesteps")
        print(f"\nMain corridor: {main_corridor} with {main_corridor_count} timesteps")

    # Identify outliers (expert points in other corridors)
    outlier_mask = (df["Expert_trajectory"] == 1) & (df[main_corridor] == 0)
    num_outliers = outlier_mask.sum()

    if verbose or num_outliers > 0:
        print(f"\nFound {num_outliers} outlier timesteps out of {total_expert_points} total expert points")

    if num_outliers > 0:
        if verbose:
            # Show which corridors have outliers
            for corridor in corridor_columns:
                if corridor == main_corridor:
                    continue
                outliers_in_corridor = df[(df["Expert_trajectory"] == 1) & (df[corridor] == 1)]
                if len(outliers_in_corridor) > 0:
                    print(f"\tOutliers in {corridor}: {len(outliers_in_corridor)} timesteps")

        # Remove expert trajectory markers only from nodes that are NOT in the main corridor
        # Nodes in multiple corridors (including main_corridor) will keep their Expert_trajectory flag
        df.loc[outlier_mask, "Expert_trajectory"] = 0
        print("Removed expert trajectory marker from outlier points")

        # Ensure all nodes in the main corridor are marked as expert trajectory
        # This preserves nodes that are in multiple corridors (one being main_corridor)
        df.loc[df[main_corridor] == 1, "Expert_trajectory"] = 1
        print(f"Set {main_corridor} as the expert trajectory (all points in this corridor are now marked)")

    # Check if outlier ratio is acceptable
    should_save = num_outliers <= max_outliers

    if not should_save:
        print(
            f"\n*** WARNING: Number of outliers ({num_outliers}) exceeds maximum threshold ({max_outliers} outliers). ***"
        )
        print("*** Dataframe will NOT be saved due to too many trajectory outliers")
    else:
        if num_outliers == 0:
            print("Expert trajectory stays in the same corridor - no outliers found")
        else:
            print(f"{num_outliers} outliers were corrected - dataframe will be saved")

    return df, should_save


def load_road_network_from_dataframe(road_network_data, sl=128, sp=10, dl=256):
    """
    Load and reshape road network data from a flattened numpy array or string representation.

    Converts from flattened 1D array back to structured format:
    - Original shape when flattened: SL × (2*SP + DL) flattened to (SL * (2*SP + DL),)
    - Returns: Dictionary with separate polylines and markings

    :param road_network_data: Flattened road network array from dataframe
    :param sl: Number of polylines (default: 128)
    :param sp: Points per polyline (default: 10)
    :param dl: Lane marking features (default: 256)
    :return: Dictionary containing reshaped polylines and markings
    """
    try:
        # Convert to numpy array if it's a string representation
        if isinstance(road_network_data, str):
            road_network_data = np.fromstring(road_network_data.strip("[]"), sep=" ")
        elif not isinstance(road_network_data, np.ndarray):
            road_network_data = np.array(road_network_data)

        # Reshape back to SL × (2*SP + DL)
        road_network_tensor = road_network_data.reshape((sl, 2 * sp + dl))

        polylines = []
        markings = []

        for i in range(sl):
            # Extract coordinates (first 2*SP elements)
            coords_flat = road_network_tensor[i, : 2 * sp]
            coords = coords_flat.reshape((sp, 2))
            polylines.append(coords)

            # Extract marking encoding (remaining DL elements)
            marking = road_network_tensor[i, 2 * sp :]
            markings.append(marking)

        return {
            "polylines": polylines,
            "markings": markings,
            "tensor": road_network_tensor,
            "dimensions": {"SL": sl, "SP": sp, "DL": dl},
        }
    except Exception as e:
        print(f"Error loading road network from dataframe: {e}")
        return None
