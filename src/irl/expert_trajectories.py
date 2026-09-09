"""
Scipt containing methods used for extracting relevant information from cr.ReachGraph and converting into a format for learning
    Currently the method save_conncomp_graph_as_dataframe is used
Created on 13.10.25
by: Joakim Vik Haukedal
"""

import ast
import os
import time
from collections import deque
from typing import Any, Literal, cast

import numpy as np
import pandas as pd
import torch
from commonroad.geometry.shape import Circle, Polygon, Rectangle, ShapeGroup
from commonroad.scenario.state import InitialState
from commonroad.scenario.trajectory import Trajectory

from irl.utils import config
from irl.utils.plot_normalization import plot_before_after_normalization


def group_lanelets_by_direction(lanelet_network, use_predecessor_successor=True):
    """
    Groups all lanelets in a CommonRoad lanelet_network into direction-consistent
    groups, splitting each group into two sides ("direction 1" / "direction 2")
    based on adj_left/adj_right + their *_same_direction flags.
    ...
    """
    lanelets = {lane.lanelet_id: lane for lane in lanelet_network.lanelets}
    visited = {}
    components = []
    for start_id in lanelets:
        if start_id in visited:
            continue
        group = {1: set(), 2: set()}
        visited[start_id] = 1
        group[1].add(start_id)
        queue = deque([(start_id, 1)])
        while queue:
            current_id, current_label = queue.popleft()
            lanelet = lanelets[current_id]
            neighbors = []
            if lanelet.adj_left is not None:
                neighbors.append((lanelet.adj_left, lanelet.adj_left_same_direction))
            if lanelet.adj_right is not None:
                neighbors.append((lanelet.adj_right, lanelet.adj_right_same_direction))
            if use_predecessor_successor:
                for pred_id in getattr(lanelet, "predecessor", []) or []:
                    neighbors.append((pred_id, True))
                for succ_id in getattr(lanelet, "successor", []) or []:
                    neighbors.append((succ_id, True))
            for neighbor_id, same_direction in neighbors:
                if neighbor_id not in lanelets:
                    continue
                label = current_label if same_direction else (3 - current_label)
                if neighbor_id in visited:
                    if visited[neighbor_id] != label:
                        print(
                            f"Warning: conflicting direction label for lanelet "
                            f"{neighbor_id} (already {visited[neighbor_id]}, "
                            f"now inferred {label} via lanelet {current_id})"
                        )
                    continue
                visited[neighbor_id] = label
                group[label].add(neighbor_id)
                queue.append((neighbor_id, label))
        components.append(group)
    return components


def _get_same_direction_lanelet_ids(lanelet_network, ego_initial_state):
    """
    Resolve the set of lanelet ids on the same side (driving direction) as the
    ego vehicle, using group_lanelets_by_direction.

    :param lanelet_network: CommonRoad LaneletNetwork
    :param ego_initial_state: Ego's initial state (Cartesian), used to locate the
        lanelet(s) the ego starts on.
    :return: Set of lanelet ids on ego's side, or None if it couldn't be resolved
        (in which case callers should fall back to not filtering).
    """
    try:
        components = group_lanelets_by_direction(lanelet_network, use_predecessor_successor=True)
        starting_lanelet_ids = lanelet_network.find_most_likely_lanelet_by_state([ego_initial_state])

        same_side = None
        for comp in components:
            for _label, ids in comp.items():
                if any(lid in ids for lid in starting_lanelet_ids):
                    same_side = ids
                    break
            if same_side is not None:
                break

        if same_side is None:
            print(
                "Warning: Could not find ego's lanelet in any direction component. "
                "Road network / obstacle direction filtering will be skipped."
            )
        return same_side
    except Exception as e:
        print(f"Warning: Could not compute same-direction lanelet ids: {e}")
        return None


def _extract_polylines_from_lanelet_network(
    scenario, initial_position, same_direction_lanelet_ids=None, sp=config.SP, sl=config.SL, dl=config.DL, ccs=None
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
    :param same_direction_lanelet_ids: Optional set of lanelet ids on the ego's side
        of traffic. If provided, obstacles whose most-likely lanelet is not in this
        set are excluded (treated as not present).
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

        polylines_with_info = []

        for lanelet in lanelet_network.lanelets:
            if same_direction_lanelet_ids is not None and lanelet.lanelet_id not in same_direction_lanelet_ids:
                continue

            center_vertices = lanelet.center_vertices

            # Get lane marking information
            left_marking = lanelet.line_marking_left_vertices.value
            right_marking = lanelet.line_marking_right_vertices.value

            for vertices, markings in [(center_vertices, (left_marking, right_marking))]:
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
                # Use Euclidean distance
                # check the minimum distance of all points in the lanelet to not remove close lanes
                distances = np.linalg.norm(sampled_polyline - initial_position[:2], axis=1)
                distance_to_ego = float(distances.min())

                # Encode lane marking attribute (dashed vs solid) for both sides of the lane
                marking_encoding = _encode_lane_markings_both_sides(left_marking, right_marking, dl)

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


def _encode_lane_markings_both_sides(left_marking, right_marking, dl):
    """
    Encode left and right lane markings into one concatenated vector of
    length dl. Each side gets dl // 2 features. Requires dl to be even.

    :param left_marking: CommonRoad LaneMarking for the left boundary
    :param right_marking: CommonRoad LaneMarking for the right boundary
    :param dl: total marking feature dimension (must be even)
    :return: array of shape (dl,) — [left_onehot | right_onehot]
    """
    assert dl % 2 == 0, "dl must be even to split evenly between left/right markings"
    half = dl // 2
    left_encoding = _encode_lane_marking(left_marking, half)
    right_encoding = _encode_lane_marking(right_marking, half)
    return np.concatenate([left_encoding, right_encoding])


def _project_point_onto_reference_path(point, reference_path):
    """
    Approximate curvilinear coordinates by projecting onto the reference polyline.

    Used as a fallback when a Cartesian point lies outside the CCS *unique* projection
    domain but is still near the ego route (common on multi-lane highD roads, where the
    outer lane can sit just outside the uniqueness border).

    :return: (``[p_lon, p_lat]``, unsigned distance to the path)
    """
    point = np.asarray(point, dtype=np.float64)
    ref = np.asarray(reference_path, dtype=np.float64)
    if len(ref) < 2:
        raise ValueError("Reference path must contain at least two vertices")

    segments = ref[1:] - ref[:-1]
    seg_len2 = np.sum(segments * segments, axis=1)
    seg_len2 = np.maximum(seg_len2, 1e-12)
    offset = point - ref[:-1]
    t = np.clip(np.sum(offset * segments, axis=1) / seg_len2, 0.0, 1.0)
    projections = ref[:-1] + t[:, np.newaxis] * segments
    distances = np.linalg.norm(projections - point, axis=1)
    index = int(np.argmin(distances))

    seg_lengths = np.sqrt(seg_len2)
    p_lon = float(np.sum(seg_lengths[:index]) + t[index] * seg_lengths[index])
    tangent = segments[index] / seg_lengths[index]
    normal = np.array([-tangent[1], tangent[0]], dtype=np.float64)
    p_lat = float(np.dot(point - projections[index], normal))
    return np.asarray([p_lon, p_lat], dtype=np.float32), float(distances[index])


def _convert_point_to_coords(point, ccs=None, max_fallback_distance: float = 50.0):
    """
    Convert a Cartesian point to curvilinear coordinates if a CCS is provided.
    If CCS is not provided, will return point as [x, y]

    The CCS unique projection domain is only a corridor around the reference path where
    the Frenet projection is mathematically unique. Being in the CommonRoad scenario does
    **not** guarantee a point is inside that domain — on highD, vehicles on the outermost
    lane are often only a few metres from the reference path but still outside the unique
    border (domain is limited by path geometry, not only ``default_proj_domain_limit``).

    Conversion order:
    1. Native CCS conversion when the point is inside the projection domain
    2. Otherwise, nearest-point projection onto ``ccs.reference_path()`` if the distance
       to the path is ``<= max_fallback_distance``
    3. Otherwise return None (vehicle is too far from the ego route)

    :param point: Point in Cartesian coordinates [x, y]
    :param ccs: Curvilinear coordinate system (optional)
    :param max_fallback_distance: Max distance to the reference path for fallback projection
    :return: [p_lon, p_lat] if converted, [x, y] if ccs is None, or None if unconvertible
    """
    point = np.asarray(point, dtype=np.float32)
    if ccs is None:
        return point[:2]

    x, y = float(point[0]), float(point[1])
    inside_domain = True
    if hasattr(ccs, "cartesian_point_inside_projection_domain"):
        inside_domain = bool(ccs.cartesian_point_inside_projection_domain(x, y))

    if inside_domain:
        try:
            curv_coords = ccs.convert_to_curvilinear_coords(x, y)
            return np.asarray([curv_coords[0], curv_coords[1]], dtype=np.float32)
        except Exception:
            # Domain check can disagree with convert; fall through to polyline projection
            pass

    try:
        reference_path = np.asarray(ccs.reference_path())
        curv_coords, distance = _project_point_onto_reference_path((x, y), reference_path)
    except Exception:
        return None

    if distance > max_fallback_distance:
        return None
    return curv_coords


def _convert_polyline_to_coords(polyline, ccs=None):
    """
    Convert a polyline from Cartesian to curvilinear coordinates.

    Points that cannot be projected near the reference path are skipped. Returns None
    if fewer than two convertible points remain.
    """
    polyline = np.asarray(polyline, dtype=np.float32)
    if ccs is None:
        return polyline

    converted = []
    for point in polyline:
        curv_point = _convert_point_to_coords(point, ccs=ccs)
        if curv_point is not None:
            converted.append(curv_point)

    if len(converted) < 2:
        return None
    return np.asarray(converted, dtype=np.float32)


def _shape_vertices_from_commonroad_shape(shape: Any):
    match shape:
        case Rectangle() as rect:
            return rect.vertices
        case Circle() as circ:
            return Polygon(circ.shapely_object.buffer(0.01).exterior).vertices
        case Polygon() as poly:
            return poly.vertices
        case ShapeGroup() as group:
            vertices = []
            for sub_shape in group.shapes:
                sub_vertices = _shape_vertices_from_commonroad_shape(sub_shape)
                if sub_vertices is not None:
                    vertices.extend(sub_vertices)
            return np.asarray(vertices) if vertices else None
        case _:
            return None


def _rectangle_wh_from_commonroad_shape(shape: Any) -> np.ndarray | None:
    """
    Extract rectangle size as ``[width, length]`` (CommonRoad convention: length along
    orientation, width perpendicular). Non-rectangle shapes are ignored with a warning.
    """
    match shape:
        case Rectangle() as rect:
            return np.asarray([float(rect.width), float(rect.length)], dtype=np.float32)
        case Circle():
            print("Warning: Ignoring non-rectangle obstacle shape (Circle); only Rectangle width/length are used.")
            return None
        case Polygon():
            print("Warning: Ignoring non-rectangle obstacle shape (Polygon); only Rectangle width/length are used.")
            return None
        case ShapeGroup():
            print("Warning: Ignoring non-rectangle obstacle shape (ShapeGroup); only Rectangle width/length are used.")
            return None
        case None:
            return None
        case _:
            print(
                f"Warning: Ignoring non-rectangle obstacle shape ({type(shape).__name__}); "
                "only Rectangle width/length are used."
            )
            return None


def _encode_obstacle_type(obstacle, num_features: int = 10):
    encoding = np.zeros(num_features, dtype=np.float32)
    obstacle_type = str(getattr(obstacle, "obstacle_type", "unknown")).lower()

    type_to_index = {
        "car": 1,
        "truck": 2,
        "bus": 3,
        "pedestrian": 4,
        "bicycle": 5,
        "motorcycle": 6,
        "train": 7,
        "priority": 8,
        "parked": 9,
    }

    for key, index in type_to_index.items():
        if key in obstacle_type and index < num_features:
            encoding[index] = 1.0
            return encoding

    encoding[0] = 1.0
    return encoding


def _state_to_tensor(state: Any, ccs=None):
    """
    Convert a CommonRoad state to a fixed feature vector.
    If CCS is not given, conversion into tensor is done in Cartesian coordinates.

    :return: Array ``[time, p_lon, p_lat, v, a, orientation, yaw_rate]``, or None if the
        position cannot be converted into the CCS projection domain.
    """
    position = _convert_point_to_coords(state.position, ccs=ccs)
    if position is None:
        return None

    velocity = float(getattr(state, "velocity", 0.0) or 0.0)
    acceleration = float(getattr(state, "acceleration", 0.0) or 0.0)
    orientation = float(getattr(state, "orientation", 0.0) or 0.0)
    yaw_rate = float(getattr(state, "yaw_rate", 0.0) or 0.0)
    time_step = float(getattr(state, "time_step", 0.0) or 0.0)

    return np.asarray(
        [time_step, position[0], position[1], velocity, acceleration, orientation, yaw_rate], dtype=np.float32
    )


def _trajectory_to_tensor(trajectory: Trajectory | None, max_length: int, ccs=None):
    """
    Convert a trajectory to a padded tensor, skipping states outside the CCS domain.

    :return: (tensor of shape ``[max_length, 7]``, number of valid converted states)
    """
    state_dim = 7
    tensor = np.zeros((max_length, state_dim), dtype=np.float32)
    length = 0

    if trajectory is None or not trajectory.state_list:
        return tensor, length

    for state in trajectory.state_list[:max_length]:
        # already handles if ccs is None that it will not convert into ccs
        state_tensor = _state_to_tensor(state, ccs=ccs)
        if state_tensor is None:
            continue
        tensor[length] = state_tensor
        length += 1

    return tensor, length


def _extract_nearest_dynamic_obstacles(
    scenario, initial_position, same_direction_lanelet_ids=None, on=config.ON, ccs=None
):
    """
    Extract the ON nearest dynamic obstacles relative to the ego initial position.

    Coordinate conventions (important — do not convert twice):
    - ``initial_position`` (ego): already in curvilinear coords ``[p_lon, p_lat]``.
      Converted upstream in ``otf_extraction.Runner._convert_trajectory_to_curvilinear``.
      Must not be passed through the CCS again.
    - Obstacle ``initial_state`` and prediction trajectories from ``scenario``:
      still Cartesian ``[x, y]``. Only the ego ground-truth trajectory is converted in
      ``otf_extraction``; ``scenario.dynamic_obstacles`` are left unchanged. These must
      be converted here via ``ccs`` when a CCS is provided.
    - Obstacle shapes are stored as intrinsic rectangle sizes ``[width, length]`` in
      meters (no coordinate-frame transform). Non-rectangle shapes are ignored.

    Obstacles that cannot be projected near the ego reference path are skipped. Note that
    highD vehicles can be on the road yet outside the CCS *unique* projection domain
    (outer lanes); those are still converted via nearest-path fallback in
    ``_convert_point_to_coords``.

    :param scenario: CommonRoad scenario (obstacle positions remain Cartesian)
    :param initial_position: Ego initial position in curvilinear coords [p_lon, p_lat]
    :param same_direction_lanelet_ids: Optional set of lanelet ids on the ego's side
        of traffic. If provided, obstacles whose most-likely lanelet is not in this
        set are excluded (treated as not present).
    :param on: Number of nearest obstacles to keep
    :param ccs: Curvilinear coordinate system used to convert obstacle Cartesian states
    """
    dynamic_obstacles = list(getattr(scenario, "dynamic_obstacles", []) or [])
    # Ego position is already curvilinear — do not convert again
    initial_position = np.asarray(initial_position[:2], dtype=np.float32)

    obstacle_type_dim = 10
    obstacle_state_dim = 7
    shape_dim = 2  # [width, length]
    empty_obstacle_tensor = {
        "types": np.zeros((on, obstacle_type_dim), dtype=np.float32),
        "shapes": np.zeros((on, shape_dim), dtype=np.float32),
        "initial_states": np.zeros((on, obstacle_state_dim), dtype=np.float32),
        "trajectories": np.zeros((on, 1, obstacle_state_dim), dtype=np.float32),
        "trajectory_lengths": np.zeros((on,), dtype=np.int64),
        "distances": np.zeros((on,), dtype=np.float32),
        "valid": np.zeros((on,), dtype=bool),
    }
    if not dynamic_obstacles:
        return empty_obstacle_tensor

    obstacle_entries = []
    skipped_outside_domain = 0
    skipped_wrong_direction = 0
    for obstacle in dynamic_obstacles:
        try:
            if same_direction_lanelet_ids is not None:
                obstacle_lanelet_ids = scenario.lanelet_network.find_most_likely_lanelet_by_state(
                    [obstacle.initial_state]
                )
                if not obstacle_lanelet_ids or not any(
                    lid in same_direction_lanelet_ids for lid in obstacle_lanelet_ids
                ):
                    skipped_wrong_direction += 1
                    continue

            initial_state = obstacle.initial_state
            # Scenario obstacle states are Cartesian and need CCS conversion
            if ccs is None:
                obstacle_position = np.asarray(initial_state.position[:2], dtype=np.float32)
            else:
                obstacle_position = _convert_point_to_coords(initial_state.position, ccs=ccs)
            if obstacle_position is None:
                skipped_outside_domain += 1
                continue

            distance = float(np.linalg.norm(obstacle_position - initial_position))

            # Prefer obstacle_shape for intrinsic size (length/width); occupancy is translated
            # but has the same dimensions for Rectangle.
            shape = getattr(obstacle, "obstacle_shape", None)
            if shape is None and hasattr(obstacle, "occupancy_at_time"):
                occupancy = obstacle.occupancy_at_time(0)
                shape = occupancy.shape if occupancy is not None else None

            shape_wh = _rectangle_wh_from_commonroad_shape(shape)
            if shape_wh is None:
                shape_wh = np.zeros((shape_dim,), dtype=np.float32)

            prediction = getattr(obstacle, "prediction", None)
            trajectory = getattr(prediction, "trajectory", None) if prediction is not None else None
            # Prediction trajectories on the scenario are Cartesian; convert via ccs
            if trajectory is not None and trajectory.state_list:
                # _trajectory_to_tensor handles if ccs is none, that it will not try to convert into ccs
                trajectory_tensor, trajectory_length = _trajectory_to_tensor(
                    trajectory, max_length=len(trajectory.state_list), ccs=ccs
                )
            else:
                trajectory_tensor, trajectory_length = _trajectory_to_tensor(None, max_length=1, ccs=ccs)

            initial_state_tensor = _state_to_tensor(initial_state, ccs=ccs)
            if initial_state_tensor is None:
                skipped_outside_domain += 1
                continue

            obstacle_entries.append(
                {
                    "distance": distance,
                    "type": _encode_obstacle_type(obstacle, obstacle_type_dim),
                    "shape": shape_wh,
                    "initial_state": initial_state_tensor,
                    "trajectory": trajectory_tensor,
                    "trajectory_length": trajectory_length,
                }
            )
        except Exception as e:
            print(f"Warning: Could not extract obstacle representation: {e}")

    if skipped_wrong_direction > 0:
        print(f"Skipped {skipped_wrong_direction} dynamic obstacle(s) driving in the opposite direction to ego.")
    if skipped_outside_domain > 0:
        print(
            f"Skipped {skipped_outside_domain} dynamic obstacle(s) outside the CCS projection domain "
            f"(Cartesian positions not uniquely projectable onto the ego reference path)."
        )

    if not obstacle_entries:
        return empty_obstacle_tensor

    obstacle_entries.sort(key=lambda item: item["distance"])
    obstacle_entries = obstacle_entries[:on]

    max_trajectory_length = max(max(entry["trajectory_length"], 1) for entry in obstacle_entries)

    obstacle_tensor = {
        "types": np.zeros((on, obstacle_type_dim), dtype=np.float32),
        "shapes": np.zeros((on, shape_dim), dtype=np.float32),
        "initial_states": np.zeros((on, obstacle_state_dim), dtype=np.float32),
        "trajectories": np.zeros((on, max_trajectory_length, obstacle_state_dim), dtype=np.float32),
        "trajectory_lengths": np.zeros((on,), dtype=np.int64),
        "distances": np.zeros((on,), dtype=np.float32),
        "valid": np.zeros((on,), dtype=bool),
    }

    for index, entry in enumerate(obstacle_entries):
        obstacle_tensor["types"][index] = entry["type"]
        obstacle_tensor["shapes"][index] = entry["shape"]
        obstacle_tensor["initial_states"][index] = entry["initial_state"]
        obstacle_tensor["trajectories"][index, : entry["trajectory_length"]] = entry["trajectory"][
            : entry["trajectory_length"]
        ]
        obstacle_tensor["trajectory_lengths"][index] = entry["trajectory_length"]
        obstacle_tensor["distances"][index] = entry["distance"]
        obstacle_tensor["valid"][index] = True  # real obstacle, regardless of trajectory_length

    return obstacle_tensor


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


def _rotation_matrix(theta: float):
    c = float(np.cos(-theta))
    s = float(np.sin(-theta))
    return np.array([[c, -s], [s, c]], dtype=np.float32)


def _convert_curvilinear_bbox_to_cartesian(
    p_lon_min, p_lat_min, p_lon_max, p_lat_max, ccs, cart_origin=None, R_cart=None
):
    """Convert a curvilinear bbox into a normalized Cartesian axis-aligned envelope."""
    if ccs is None:
        return float(p_lon_min), float(p_lat_min), float(p_lon_max), float(p_lat_max)

    corners = np.asarray(
        [
            [p_lon_min, p_lat_min],
            [p_lon_min, p_lat_max],
            [p_lon_max, p_lat_min],
            [p_lon_max, p_lat_max],
        ],
        dtype=np.float32,
    )
    cartesian_corners = np.asarray(
        [np.asarray(ccs.convert_to_cartesian_coords(float(lon), float(lat)), dtype=np.float32) for lon, lat in corners],
        dtype=np.float32,
    )

    if cart_origin is not None and R_cart is not None:
        cartesian_corners = (R_cart.dot((cartesian_corners - cart_origin).T)).T

    return (
        float(np.min(cartesian_corners[:, 0])),
        float(np.min(cartesian_corners[:, 1])),
        float(np.max(cartesian_corners[:, 0])),
        float(np.max(cartesian_corners[:, 1])),
    )


def _reference_orientation_at_lon(ccs, p_lon: float) -> float:
    """Return the Cartesian heading of the CCS reference path at a curvilinear lon."""
    if ccs is None:
        return 0.0
    try:
        tangent = ccs.tangent(p_lon)
        if hasattr(tangent, "x") and hasattr(tangent, "y"):
            t_x = tangent.x() if callable(tangent.x) else tangent.x
            t_y = tangent.y() if callable(tangent.y) else tangent.y
        else:
            t_x, t_y = tangent[0], tangent[1]
        t_x = cast(float, t_x)
        t_y = cast(float, t_y)
        return float(np.arctan2(t_y, t_x))
    except Exception:
        try:
            p_plus = np.asarray(ccs.convert_to_cartesian_coords(p_lon + 0.1, 0.0), dtype=np.float32)
            p_minus = np.asarray(ccs.convert_to_cartesian_coords(p_lon - 0.1, 0.0), dtype=np.float32)
            return float(np.arctan2(float(p_plus[1] - p_minus[1]), float(p_plus[0] - p_minus[0])))
        except Exception:
            return 0.0


def _convert_curvilinear_velocity_bbox_to_cartesian(
    v_lon_min, v_lat_min, v_lon_max, v_lat_max, ccs, p_lon_ref: float, R_cart=None
):
    """Convert a curvilinear velocity bbox into a normalized Cartesian axis-aligned envelope."""
    if ccs is None:
        return float(v_lon_min), float(v_lat_min), float(v_lon_max), float(v_lat_max)

    psi_ref = _reference_orientation_at_lon(ccs, p_lon_ref)
    c = float(np.cos(psi_ref))
    s = float(np.sin(psi_ref))

    corners = np.asarray(
        [
            [v_lon_min, v_lat_min],
            [v_lon_min, v_lat_max],
            [v_lon_max, v_lat_min],
            [v_lon_max, v_lat_max],
        ],
        dtype=np.float32,
    )
    # local-road-heading rotation (lane frame -> scenario Cartesian frame)
    cartesian_corners = np.asarray([[vx * c - vy * s, vx * s + vy * c] for vx, vy in corners], dtype=np.float32)

    # ego-normalization rotation (velocities are vectors -> rotate only, never translate)
    if R_cart is not None:
        cartesian_corners = (R_cart.dot(cartesian_corners.T)).T

    return (
        float(np.min(cartesian_corners[:, 0])),
        float(np.min(cartesian_corners[:, 1])),
        float(np.max(cartesian_corners[:, 0])),
        float(np.max(cartesian_corners[:, 1])),
    )


def create_and_save_scenario_tensors(
    scenario_name=None,
    expert_trajectory_ground_truth_curvilinear: Trajectory = None,
    expert_initial_state: InitialState = None,
    scenario=None,
    ccs=None,
    should_save=True,
    planning_problem=None,
    reference_path=None,
):
    """
    Function that gets the scenario and expert trajectory information and creates tensors of the nearest obstacles and the road network in the driving direction of the ego vehicle.
    The road network and obstacle trajectories are normalized based on the initial state of the ego vehicle as coordinate (0,0)
    The function directly saves the created Tensors.

    :param scenario_name: Name of the scenario - needed for filenames of the tensors
    :param expert_trajectory_ground_truth_curvilinear: Ground truth trajectory of the ego vehicle (Curvilinear Coordinate System)
    :param expert_initial_state: Initial state of the ego vehicle (Cartesian Coordinate System)
    :param scenario: CommonRoad scenario containing lanelet network and dynamic obstacles
    :param ccs: Curvilinear coordinate system for coordinate conversions - can be None - if None, no transformation into curvilinear coordinates
    :param should_save: Whether to save the created tensors
    :param planning_problem: CommonRoad Planning Problem to extract the initial state and goal region
    :param reference_path: Reference path for the ego vehicle from the route planner
    """
    # Cartesian normalization: reference = expert_initial_state (Cartesian coordinates)
    cart_origin = None
    cart_yaw = 0.0
    if expert_initial_state is not None:
        try:
            cart_origin = np.asarray(expert_initial_state.position[:2], dtype=np.float32)
            cart_yaw = float(getattr(expert_initial_state, "orientation", 0.0) or 0.0)
        except Exception:
            cart_origin = None

    R_cart = _rotation_matrix(cart_yaw) if cart_origin is not None else None

    # create obstacle tensor and roadnetwork tensor for the scenario encoder
    obstacle_tensor, road_network_tensor, planning_problem_tensor = create_scenario_tensors(
        R_cart, cart_origin, cart_yaw, expert_initial_state, scenario, planning_problem, reference_path
    )

    if config.store_DF and should_save:
        folder_path = config.folder_path_DF[0]  # take the first index of the folder paths
        os.makedirs(folder_path, exist_ok=True)
        stem = scenario_name if scenario_name is not None else config.time_at_computation

        # save plots of normalization
        if config.verbose and expert_trajectory_ground_truth_curvilinear is not None:
            _, _ = plot_before_after_normalization(
                scenario=scenario,
                expert_initial_state=expert_initial_state,
                expert_trajectory_ground_truth=expert_trajectory_ground_truth_curvilinear,  # optional
                planning_problem=planning_problem,
                reference_path=reference_path,
                ccs=ccs,
                expert_trajectory_frame="curvilinear",  # or "cartesian"
                save_path=f"data/plots/normalization/planning_problem/goal_state/{stem}.png",
                scenario_name=stem,
                show=False,
            )

        # save tensor data as pytorch tensor
        road_network_path = f"{folder_path}{stem}_RoadNetwork.pt"
        obstacle_path = f"{folder_path}{stem}_Obstacles.pt"
        planning_problem_path = f"{folder_path}{stem}_PlanningProblem.pt"

        if road_network_tensor is not None:
            torch.save(
                {
                    "coordinates": torch.as_tensor(road_network_tensor["coordinates"], dtype=torch.float32),
                    "markings": torch.as_tensor(road_network_tensor["markings"], dtype=torch.float32),
                },
                road_network_path,
            )

        if obstacle_tensor is not None:
            torch.save(
                {
                    "types": torch.as_tensor(obstacle_tensor["types"], dtype=torch.float32),
                    "shapes": torch.as_tensor(obstacle_tensor["shapes"], dtype=torch.float32),
                    "initial_states": torch.as_tensor(obstacle_tensor["initial_states"], dtype=torch.float32),
                    "trajectories": torch.as_tensor(obstacle_tensor["trajectories"], dtype=torch.float32),
                    "trajectory_lengths": torch.as_tensor(obstacle_tensor["trajectory_lengths"], dtype=torch.int64),
                    "distances": torch.as_tensor(obstacle_tensor["distances"], dtype=torch.float32),
                    "valid": torch.as_tensor(obstacle_tensor["valid"], dtype=torch.bool),
                },
                obstacle_path,
            )

        if planning_problem_tensor is not None:
            torch.save(
                {
                    "initial_state": torch.as_tensor(planning_problem_tensor["initial_state"], dtype=torch.float32),
                    "goal_position": torch.as_tensor(planning_problem_tensor["goal_position"], dtype=torch.float32),
                    "goal_extent": torch.as_tensor(planning_problem_tensor["goal_extent"], dtype=torch.float32),
                    "goal_shape_orientation": torch.as_tensor(
                        planning_problem_tensor["goal_shape_orientation"], dtype=torch.float32
                    ),
                    "goal_orientation": torch.as_tensor(
                        planning_problem_tensor["goal_orientation"], dtype=torch.float32
                    ),
                    "goal_orientation_present": torch.as_tensor(
                        planning_problem_tensor["goal_orientation_present"], dtype=torch.bool
                    ),
                    "goal_time": torch.as_tensor(planning_problem_tensor["goal_time"], dtype=torch.float32),
                    "goal_velocity": torch.as_tensor(planning_problem_tensor["goal_velocity"], dtype=torch.float32),
                    "goal_velocity_present": torch.as_tensor(
                        planning_problem_tensor["goal_velocity_present"], dtype=torch.bool
                    ),
                    "reference_path": torch.as_tensor(planning_problem_tensor["reference_path"], dtype=torch.float32),
                    "reference_path_mask": torch.as_tensor(
                        planning_problem_tensor["reference_path_mask"], dtype=torch.bool
                    ),
                },
                planning_problem_path,
            )


def save_conncomp_graph_as_dataframe(
    component_graph,
    driving_corridors,
    scenario_name=None,
    expert_trajectory_ground_truth_curvilinear: Trajectory = None,
    expert_trajectory_ground_truth_cartesian: Trajectory = None,
    scenario=None,
    planning_problem=None,
    reference_path=None,
    ccs=None,
):
    """
    Method to save connectedComponents graphs as Dataframes stored as .parquet files for tabular data and as .pt for all pytorch tensors
        method is to be called after the complete connected component graph has been calculated by otf_extraction
    The input for the IRL agent is also computed and stored in the .parquet and .pt file.
    Road network information is included if scenario and CCS are provided.

    :param component_graph: The Connected Component Graph generated by otf_extraction
    :param driving_corridors: List of driving corridors generated by otf_extraction
    :param scenario_name: Name of the current scenario, used to save the .parquet and .pt files
    :param expert_trajectory_ground_truth_curvilinear: Expert trajectory already converted to CCS coordinates
    :param expert_trajectory_ground_truth_cartesian: Original Cartesian expert trajectory before CCS conversion
    :param scenario: CommonRoad scenario containing lanelet network (optional, for road network extraction)
    :param planning_problem: CommonRoad Planning Problem to extract intial state and goal region for scenario encoder input
    :param reference_path: Reference path of the ego vehicle created by the route planner
    :param ccs: Curvilinear coordinate system (for coordinate conversions for expert trajectory for connected components)
    :return: None
    """
    verbose = config.verbose
    if expert_trajectory_ground_truth_cartesian is None or expert_trajectory_ground_truth_curvilinear is None:
        raise ValueError(
            "Both expert_trajectory_ground_truth_cartesian and expert_trajectory_ground_truth_curvilinear cannot be None, as we currently need the trajectory in cartesian and curvilinear coordinates!"
        )

    expert_initial_state = expert_trajectory_ground_truth_cartesian.state_list[0]
    print("=====Saving the Connected Component Graph as parquet and pt files=====")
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

    # --- Normalization helpers ---
    # Curvilinear normalization: reference = first timestep of expert_trajectory_ground_truth
    curv_origin = None
    curv_yaw = 0.0
    if expert_trajectory_ground_truth_curvilinear is not None and expert_trajectory_ground_truth_curvilinear.state_list:
        try:
            s0 = expert_trajectory_ground_truth_curvilinear.state_list[0]
            curv_origin = np.asarray(s0.position[:2], dtype=np.float32)
            curv_yaw = float(getattr(s0, "orientation", 0.0) or 0.0)
        except Exception:
            curv_origin = None

    R_curv = _rotation_matrix(curv_yaw) if curv_origin is not None else None

    cart_origin = None
    cart_yaw = 0.0
    if expert_initial_state is not None:
        try:
            cart_origin = np.asarray(expert_initial_state.position[:2], dtype=np.float32)
            cart_yaw = float(getattr(expert_initial_state, "orientation", 0.0) or 0.0)
        except Exception:
            cart_origin = None

    R_cart = _rotation_matrix(cart_yaw) if cart_origin is not None else None

    if verbose:
        print(reach_graph_dataframe)

    corridor_cols = [f"Corridor_{i}" for i in range(len(driving_corridors))]

    reach_graph_dataframe = pd.concat(
        [
            reach_graph_dataframe,
            pd.DataFrame(
                0,
                index=reach_graph_dataframe.index,
                columns=corridor_cols,
                dtype=np.uint8,
            ),
        ],
        axis=1,
    )
    # set index for easier finding of rows during loop
    reach_graph_dataframe.set_index(
        ["ReachNode_id", "ConnComp_id"],
        inplace=True,
    )

    comp_graph_dataframe = pd.concat(
        [
            comp_graph_dataframe,
            pd.DataFrame(
                0,
                index=comp_graph_dataframe.index,
                columns=corridor_cols,
                dtype=np.uint8,
            ),
        ],
        axis=1,
    )
    comp_graph_dataframe.set_index("ConnComp_id", inplace=True)

    for i, corridor in enumerate(driving_corridors):
        if verbose:
            print(f"Driving corridor {i}")
        g = corridor.reach_graph
        for step in range(g.initial_step, g.final_step + 1):
            seen_vertices = set()
            all_comp_vertices = set()
            nodes_in_comp = g.get_vertices_at_step(step)
            p_TotalArea_ConnComp = 0
            v_TotalArea_ConnComp = 0

            p_lon_min_cart_bb = float("inf")
            p_lat_min_cart_bb = float("inf")
            p_lon_max_cart_bb = float("-inf")
            p_lat_max_cart_bb = float("-inf")
            v_lon_min_cart_bb = float("inf")
            v_lat_min_cart_bb = float("inf")
            v_lon_max_cart_bb = float("-inf")
            v_lat_max_cart_bb = float("-inf")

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
                comps_containing_node = reach_graph_dataframe.loc[node_identifier].index.tolist()

                # ReachNode Computations (velocity and position, values and Bounding boxes)
                s = node.set
                # raw values (curvilinear)
                p_lon_min = float(s.p_lon_min)  # minimal longitudinal position
                p_lat_min = float(s.p_lat_min)  # minimal lateral position
                p_lon_max = float(s.p_lon_max)  # ... (you get it)
                p_lat_max = float(s.p_lat_max)
                v_lon_min = float(s.v_lon_min)  # minimal longitudinal velocity
                v_lat_min = float(s.v_lat_min)  # ... (and so on)
                v_lon_max = float(s.v_lon_max)
                v_lat_max = float(s.v_lat_max)

                p_lon_ref = 0.5 * (p_lon_min + p_lon_max)
                try:
                    v_cart = _convert_curvilinear_velocity_bbox_to_cartesian(
                        v_lon_min, v_lat_min, v_lon_max, v_lat_max, ccs, p_lon_ref=p_lon_ref, R_cart=R_cart
                    )
                except Exception:
                    v_cart = (v_lon_min, v_lat_min, v_lon_max, v_lat_max)
                v_lon_min_cart_bb = min(v_lon_min_cart_bb, v_cart[0])
                v_lat_min_cart_bb = min(v_lat_min_cart_bb, v_cart[1])
                v_lon_max_cart_bb = max(v_lon_max_cart_bb, v_cart[2])
                v_lat_max_cart_bb = max(v_lat_max_cart_bb, v_cart[3])

                try:
                    p_cart = _convert_curvilinear_bbox_to_cartesian(
                        p_lon_min, p_lat_min, p_lon_max, p_lat_max, ccs, cart_origin=cart_origin, R_cart=R_cart
                    )
                except Exception:
                    p_cart = (p_lon_min, p_lat_min, p_lon_max, p_lat_max)
                p_lon_min_cart_bb = min(p_lon_min_cart_bb, p_cart[0])
                p_lat_min_cart_bb = min(p_lat_min_cart_bb, p_cart[1])
                p_lon_max_cart_bb = max(p_lon_max_cart_bb, p_cart[2])
                p_lat_max_cart_bb = max(p_lat_max_cart_bb, p_cart[3])

                # Apply curvilinear normalization (translate & rotate) if available
                # keep the driving corridors in curvilinear for learning features; only sidecar Cartesian envelopes are stored separately
                if curv_origin is not None and R_curv is not None:
                    try:
                        p_corners = np.array(
                            [
                                [p_lon_min, p_lat_min],
                                [p_lon_min, p_lat_max],
                                [p_lon_max, p_lat_min],
                                [p_lon_max, p_lat_max],
                            ],
                            dtype=np.float32,
                        )
                        p_trans = (R_curv.dot((p_corners - curv_origin).T)).T
                        p_lon_min_t, p_lat_min_t = np.min(p_trans, axis=0)
                        p_lon_max_t, p_lat_max_t = np.max(p_trans, axis=0)

                        v_corners = np.array(
                            [
                                [v_lon_min, v_lat_min],
                                [v_lon_min, v_lat_max],
                                [v_lon_max, v_lat_min],
                                [v_lon_max, v_lat_max],
                            ],
                            dtype=np.float32,
                        )
                        v_trans = (R_curv.dot((v_corners).T)).T  # velocities are relative vectors, do not translate
                        v_lon_min_t, v_lat_min_t = np.min(v_trans, axis=0)
                        v_lon_max_t, v_lat_max_t = np.max(v_trans, axis=0)

                        # Replace vars used later with transformed versions
                        p_lon_min, p_lat_min, p_lon_max, p_lat_max = (
                            float(p_lon_min_t),
                            float(p_lat_min_t),
                            float(p_lon_max_t),
                            float(p_lat_max_t),
                        )
                        v_lon_min, v_lat_min, v_lon_max, v_lat_max = (
                            float(v_lon_min_t),
                            float(v_lat_min_t),
                            float(v_lon_max_t),
                            float(v_lat_max_t),
                        )
                    except Exception:
                        # Fallback: keep original values if transform fails
                        pass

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
                    reach_graph_dataframe.loc[(node_identifier, comp_vertex), node_info_used_in_training] = [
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
                    reach_graph_dataframe.loc[(node_identifier, comp_vertex), f"Corridor_{i}"] = (
                        1  # Simple one-hot encoding
                    )
                    reach_graph_dataframe.loc[(node_identifier, comp_vertex), "Timestep"] = step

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
                comp_graph_dataframe.loc[comp_vertex, "Num_nodes"] = len(nodes_in_comp)
                comp_graph_dataframe.loc[comp_vertex, "Nodes_in_comp"] = str(nodes_in_comp)
                # Add position and velocity summed up area information
                comp_graph_dataframe.loc[comp_vertex, "p_area"] = p_TotalArea_ConnComp
                comp_graph_dataframe.loc[comp_vertex, "v_area"] = v_TotalArea_ConnComp

                # Add bounding box corners and total area to ConnectedComponentGraph DataFrame
                comp_graph_dataframe.loc[comp_vertex, "p_lon_max_bb"] = p_lon_max_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lon_min_bb"] = p_lon_min_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lat_max_bb"] = p_lat_max_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lat_min_bb"] = p_lat_min_bb
                comp_graph_dataframe.loc[comp_vertex, "p_area_bb"] = p_area_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lon_max_bb_cartesian"] = p_lon_max_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lon_min_bb_cartesian"] = p_lon_min_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lat_max_bb_cartesian"] = p_lat_max_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "p_lat_min_bb_cartesian"] = p_lat_min_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lon_max_bb"] = v_lon_max_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lon_min_bb"] = v_lon_min_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lat_max_bb"] = v_lat_max_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lat_min_bb"] = v_lat_min_bb
                comp_graph_dataframe.loc[comp_vertex, "v_area_bb"] = v_area_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lon_max_bb_cartesian"] = v_lon_max_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lon_min_bb_cartesian"] = v_lon_min_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lat_max_bb_cartesian"] = v_lat_max_cart_bb
                comp_graph_dataframe.loc[comp_vertex, "v_lat_min_bb_cartesian"] = v_lat_min_cart_bb

                # Add one-hot encoding for driving coridors
                comp_graph_dataframe.loc[comp_vertex, f"Corridor_{i}"] = 1

    reach_graph_dataframe.infer_objects()
    comp_graph_dataframe.infer_objects()

    # Prefer the original Cartesian expert trajectory for the decision step.
    traj_to_use = (
        expert_trajectory_ground_truth_cartesian
        if expert_trajectory_ground_truth_cartesian is not None
        else expert_trajectory_ground_truth_curvilinear
    )
    if expert_trajectory_ground_truth_curvilinear is not None and curv_origin is not None and R_curv is not None:

        class _TransformedTrajectory:
            def __init__(self, original, origin, R):
                self._orig = original
                self._origin = origin
                self._R = R

            @property
            def state_list(self):
                transformed = []
                for s in self._orig.state_list:
                    new = type("S", (), {})()
                    pos = np.asarray(s.position[:2], dtype=np.float32)
                    new.position = tuple((self._R.dot((pos - self._origin))))
                    new.orientation = float(getattr(s, "orientation", 0.0) - curv_yaw)
                    new.time_step = getattr(s, "time_step", None)
                    transformed.append(new)
                return transformed

            def state_at_time_step(self, ts):
                s = self._orig.state_at_time_step(ts)
                new = type("S", (), {})()
                pos = np.asarray(s.position[:2], dtype=np.float32)
                new.position = tuple((self._R.dot((pos - self._origin))))
                new.orientation = float(getattr(s, "orientation", 0.0) - curv_yaw)
                new.time_step = getattr(s, "time_step", None)
                return new

        traj_to_use = _TransformedTrajectory(expert_trajectory_ground_truth_curvilinear, curv_origin, R_curv)

    if expert_trajectory_ground_truth_cartesian is not None and cart_origin is not None and R_cart is not None:

        class _CartesianNormalizedTrajectory:
            def __init__(self, original, origin, R, yaw):
                self._orig = original
                self._origin = origin
                self._R = R
                self._yaw = yaw

            def state_at_time_step(self, ts):
                s = self._orig.state_at_time_step(ts)
                new = type("S", (), {})()
                pos = np.asarray(s.position[:2], dtype=np.float32)
                new.position = tuple(self._R.dot(pos - self._origin))
                new.orientation = float(getattr(s, "orientation", 0.0) - self._yaw)
                new.time_step = getattr(s, "time_step", None)
                return new

            @property
            def state_list(self):
                return self._orig.state_list

        traj_to_use = _CartesianNormalizedTrajectory(
            expert_trajectory_ground_truth_cartesian, cart_origin, R_cart, cart_yaw
        )

    decision_df = comp_graph_dataframe
    if config.HEURISTIC == "trajectory" and expert_trajectory_ground_truth_cartesian is not None:
        decision_df = comp_graph_dataframe.copy(deep=True)
        decision_df["p_lon_min_bb"] = decision_df["p_lon_min_bb_cartesian"]
        decision_df["p_lat_min_bb"] = decision_df["p_lat_min_bb_cartesian"]
        decision_df["p_lon_max_bb"] = decision_df["p_lon_max_bb_cartesian"]
        decision_df["p_lat_max_bb"] = decision_df["p_lat_max_bb_cartesian"]

    ex_traj = decide_expert_trajectory(
        decision_df, heuristic=config.HEURISTIC, expert_trajectory_ground_truth=traj_to_use
    )  # Decide the expert trajectory

    if decision_df is not comp_graph_dataframe and "Expert_trajectory" in decision_df.columns:
        comp_graph_dataframe["Expert_trajectory"] = decision_df["Expert_trajectory"]
        if "Traj_Distance_to_Comp" in decision_df.columns:
            comp_graph_dataframe["Traj_Distance_to_Comp"] = decision_df["Traj_Distance_to_Comp"]

    should_save = config.store_DF
    if config.HEURISTIC == "trajectory":
        # Clean up dataframe if the expert trajectory is switching between driving corridors
        comp_graph_dataframe, should_save = _cleanup_expert_trajectory_outliers(comp_graph_dataframe, verbose=verbose)
        # check if the last connected component is not too far away from the actual experts trajectors - if it is outside of the accepted distance, then don't save
        if should_save and "Traj_Distance_to_Comp" in comp_graph_dataframe.columns:
            last_timestep = comp_graph_dataframe["Timestep"].max()
            last_step_rows = comp_graph_dataframe[
                (comp_graph_dataframe["Timestep"] == last_timestep)
                # & (comp_graph_dataframe["Expert_trajectory"] == True)
            ]
            min_distance_last_comp = last_step_rows["Traj_Distance_to_Comp"].min()

            if min_distance_last_comp > config.MAX_DISTANCE_TO_EXPERT:
                should_save = False
                if verbose:
                    print(
                        f"Last connected component's distance to expert trajectory "
                        f"({min_distance_last_comp:.2f}) exceeds config.MAX_DISTANCE_TO_EXPERT "
                        f"({config.MAX_DISTANCE_TO_EXPERT}); not saving."
                    )

    if verbose:
        print(f"*** {ex_traj} is chosen as the expert trajectory (driving corridor)")
        print("*****" * 6, "Reach Graph", "*****" * 6)
        print(reach_graph_dataframe.info())
        print("*****" * 6, "Component Graph", "*****" * 6)
        print(comp_graph_dataframe.info())

    if config.store_DF and should_save:
        folder_path = config.folder_path_DF[0]  # take the first index of the folder paths
        os.makedirs(folder_path, exist_ok=True)
        stem = scenario_name if scenario_name is not None else config.time_at_computation

        # save tabular data as parquet - faster reading and writing
        reach_path = f"{folder_path}{stem}_ReachGraph.parquet"
        comp_path = f"{folder_path}{stem}_ConnCompGraph.parquet"
        reach_graph_dataframe.reset_index(inplace=True)
        comp_graph_dataframe.reset_index(inplace=True)

        reach_graph_dataframe.to_parquet(reach_path, index=False)
        comp_graph_dataframe.to_parquet(comp_path, index=False)

        # create obstacle tensor and roadnetwork tensor for the scenario encoder
        create_and_save_scenario_tensors(
            scenario_name,
            expert_trajectory_ground_truth_curvilinear,
            expert_initial_state,
            scenario,
            ccs,
            should_save,
            planning_problem,
            reference_path,
        )


def create_scenario_tensors(
    R_cart, cart_origin, cart_yaw, expert_initial_state, scenario, planning_problem, reference_path
):
    """
    Create two Tensors representing the scenario. One tensor captures the nearest dynamic obstacles and the other the road network, both only for the driving direction of the ego vehicle.
    Both Tensors are normalized based on the experts initial state being (0,0) in the coordinate system. The road network is extracted from the scenario if provided, otherwise it will be None.

    :param R_cart: Rotation matrix for the cartesian coordinate system
    :param cart_origin: Origin of the cartesian coordinate system - being the original initial state of the ego vehicle
    :param cart_yaw: Yaw angle of the cartesian coordinate system
    :param expert_initial_state: Initial state of the ego vehicle (in Cartesian coordinates)
    :param scenario: Commonroad Scenario
    :param planning_problem: Commonroad Planning Problem to extract the initial state and goal region
    :param reference_path: Reference path for the ego vehicle from the route planner

    :returns Obstacle Tensor, Roadnetwork Tensor, Planning Problem Tensor
    """
    # Extract road network information if scenario is provided
    road_network_tensor = None
    obstacle_tensor = None
    if scenario is not None:
        print("=====Extracting road network information=====")
        # we use cartesian expert initial state as we want to stay in cartesian coordinate system
        initial_state = expert_initial_state
        initial_position = np.array(initial_state.position)

        same_direction_lanelet_ids = _get_same_direction_lanelet_ids(scenario.lanelet_network, expert_initial_state)

        road_network_tensor = _extract_polylines_from_lanelet_network(
            scenario,
            initial_position,
            same_direction_lanelet_ids=same_direction_lanelet_ids,
            sp=config.SP,
            sl=config.SL,
            dl=config.DL,
            ccs=None,
        )

        # Normalize road network coordinates to expert_initial_state (Cartesian) if provided
        if road_network_tensor is not None and cart_origin is not None and R_cart is not None:
            try:
                coords = road_network_tensor["coordinates"]  # shape: (SL, 2*SP)
                SL = coords.shape[0]
                sp = int(coords.shape[1] // 2)
                coords_reshaped = coords.reshape((SL, sp, 2)).astype(np.float32)
                for i in range(SL):
                    coords_reshaped[i] = (R_cart.dot((coords_reshaped[i] - cart_origin).T)).T
                road_network_tensor["coordinates"] = coords_reshaped.reshape((SL, 2 * sp))
            except Exception as e:
                print(f"Warning: Could not normalize road network coordinates: {e}")

        if road_network_tensor is not None:
            print(
                f"Coordinates shape: {road_network_tensor['coordinates'].shape}, "
                f"Markings shape: {road_network_tensor['markings'].shape}"
            )
        else:
            print("Warning: Could not extract road network from scenario")

        print("=====Extracting nearest obstacle information=====")
        obstacle_tensor = _extract_nearest_dynamic_obstacles(
            scenario,
            expert_initial_state.position,
            same_direction_lanelet_ids=same_direction_lanelet_ids,
            on=config.ON,
            ccs=None,
        )
        print(
            f"Obstacle types shape: {obstacle_tensor['types'].shape}, "
            f"Obstacle shapes shape: {obstacle_tensor['shapes'].shape}, "
            f"Obstacle trajectories shape: {obstacle_tensor['trajectories'].shape}"
        )
        # Normalize obstacle coordinates (Cartesian) to expert_initial_state if provided.
        # Shapes are intrinsic [width, length] in meters — no ego-frame transform.
        if obstacle_tensor is not None and cart_origin is not None and R_cart is not None:
            try:
                # initial_states: (on, 7) -> position at indices 1,2, orientation at 5
                for i in range(obstacle_tensor["initial_states"].shape[0]):
                    pos = obstacle_tensor["initial_states"][i, 1:3]
                    newpos = R_cart.dot((pos - cart_origin))
                    obstacle_tensor["initial_states"][i, 1:3] = newpos
                    # adjust orientation to rotated frame
                    obstacle_tensor["initial_states"][i, 5] = float(obstacle_tensor["initial_states"][i, 5] - cart_yaw)
            except Exception as e:
                print(f"Warning: Could not normalize obstacle initial states: {e}")

            try:
                # trajectories: (on, T, 7) -> positions at :, :, 1:3 and orientation at 5
                for i in range(obstacle_tensor["trajectories"].shape[0]):  # i is ith obstacle
                    for t in range(obstacle_tensor["trajectories"].shape[1]):  # t is timestep t
                        pos = obstacle_tensor["trajectories"][i, t, 1:3]
                        newpos = R_cart.dot((pos - cart_origin))
                        obstacle_tensor["trajectories"][i, t, 1:3] = newpos
                        obstacle_tensor["trajectories"][i, t, 5] = float(
                            obstacle_tensor["trajectories"][i, t, 5] - cart_yaw
                        )
            except Exception as e:
                print(f"Warning: Could not normalize obstacle trajectories: {e}")
    elif scenario is None:
        print("Warning: Scenario not provided. Road network information will not be extracted.")

    planning_problem_tensor = None
    if planning_problem is not None and reference_path is not None:
        planning_problem_tensor = _extract_planning_problem_tensor(
            planning_problem,
            reference_path,
            R_cart,
            cart_origin,
            cart_yaw,
        )
    return obstacle_tensor, road_network_tensor, planning_problem_tensor


def _extract_planning_problem_tensor(planning_problem, reference_path, R_cart, cart_origin, cart_yaw, rp_points=15):
    """
    Build a tensor representation of the planning problem: initial state,
    goal region (single goal state, Rectangle shape), and reference path —
    all normalized into the ego's local (rotated/translated) frame.

    :param planning_problem: CommonRoad PlanningProblem
    :param reference_path: (N, 2) array from the route planner
    :param R_cart, cart_origin, cart_yaw: normalization params (same as elsewhere)
    :param rp_points: fixed number of points to resample the reference path to

    :returns dict with keys: initial_state, goal_position, goal_extent,
             goal_orientation, goal_orientation_present, goal_time,
             goal_velocity, goal_velocity_present,
             reference_path, reference_path_mask
    """
    init = planning_problem.initial_state

    def _get(attr, default=0.0):
        val = getattr(init, attr, default)
        return float(val) if val is not None else default

    initial_state = np.array(
        [
            _get("time_step"),
            init.position[0],
            init.position[1],
            _get("velocity"),
            _get("acceleration"),
            _get("orientation"),
            _get("yaw_rate"),
        ],
        dtype=np.float32,
    )
    initial_state[1:3] = R_cart.dot(initial_state[1:3] - cart_origin)
    initial_state[5] = initial_state[5] - cart_yaw

    # ---- Goal region: exactly one state, Polygon position ----
    goal_state = planning_problem.goal.state_list[0]
    goal_shape = goal_state.position  # Polygon

    # Polygon shape: derive center, extent, and orientation from vertices
    verts = np.array(goal_shape.vertices, dtype=np.float64)
    # Drop the closing vertex if the polygon repeats the first point at the end
    if len(verts) > 1 and np.allclose(verts[0], verts[-1]):
        verts = verts[:-1]

    center = verts.mean(axis=0).astype(np.float32)

    # Orientation: angle of the edge from vertex 0 -> vertex 1
    edge = verts[1] - verts[0]
    shape_orientation = float(np.arctan2(edge[1], edge[0]))

    # Extent: half-lengths along the local (rotated) rectangle axes
    c, s = np.cos(-shape_orientation), np.sin(-shape_orientation)
    rot_inv = np.array([[c, -s], [s, c]])
    local_verts = (rot_inv @ (verts - center).T).T
    goal_extent = np.array(
        [
            (local_verts[:, 0].max() - local_verts[:, 0].min()) / 2.0,
            (local_verts[:, 1].max() - local_verts[:, 1].min()) / 2.0,
        ],
        dtype=np.float32,
    )

    goal_position = R_cart.dot(center - cart_origin).astype(np.float32)
    # rectangle's own orientation (its heading), normalized into ego frame
    goal_shape_orientation = shape_orientation - cart_yaw

    goal_orientation = np.zeros((2,), dtype=np.float32)
    goal_orientation_present = False
    if getattr(goal_state, "orientation", None) is not None:
        oi = goal_state.orientation
        goal_orientation[:] = [oi.start - cart_yaw, oi.end - cart_yaw]
        goal_orientation_present = True

    ti = goal_state.time_step
    goal_time = np.array([ti.start, ti.end], dtype=np.float32)

    goal_velocity = np.zeros((2,), dtype=np.float32)
    goal_velocity_present = False
    if getattr(goal_state, "velocity", None) is not None:
        vi = goal_state.velocity
        goal_velocity[:] = [vi.start, vi.end]
        goal_velocity_present = True

    # ---- Reference path: resample to fixed length, then normalize ----
    reference_path_tensor = np.zeros((rp_points, 2), dtype=np.float32)
    reference_path_mask = np.zeros((rp_points,), dtype=bool)
    if reference_path is not None and len(reference_path) > 0:
        rp = np.asarray(reference_path, dtype=np.float64)
        if len(rp) != rp_points:
            cumdist = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(rp, axis=0), axis=1))))
            target = np.linspace(0.0, cumdist[-1], rp_points)
            rp_resampled = np.stack(
                [np.interp(target, cumdist, rp[:, 0]), np.interp(target, cumdist, rp[:, 1])], axis=1
            )
        else:
            rp_resampled = rp
        rp_resampled = R_cart.dot((rp_resampled - cart_origin).T).T
        reference_path_tensor[:] = rp_resampled.astype(np.float32)
        reference_path_mask[:] = True

    return {
        "initial_state": initial_state,
        "goal_position": goal_position,
        "goal_extent": goal_extent,
        "goal_shape_orientation": goal_shape_orientation,
        "goal_orientation": goal_orientation,
        "goal_orientation_present": goal_orientation_present,
        "goal_time": goal_time,
        "goal_velocity": goal_velocity,
        "goal_velocity_present": goal_velocity_present,
        "reference_path": reference_path_tensor,
        "reference_path_mask": reference_path_mask,
    }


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


def _as_list(value):
    """Predecessor/Successor columns may come back as actual lists or as their
    string repr (e.g. from a CSV round-trip). Normalize to a list either way."""
    if isinstance(value, list):
        return value
    if isinstance(value, str):
        return ast.literal_eval(value)
    return []


def decide_expert_trajectory(
    df, heuristic: Literal["area", "trajectory"] = "area", expert_trajectory_ground_truth: Trajectory = None
):
    """
    Determines the expert driving corridor.

    heuristic="area": as before - largest total bounding-box area across the whole scenario.

    heuristic="trajectory": walks the timesteps BACKWARD, starting from the last timestep
        (closest to the expert's known final state) toward the first. At each timestep,
        picks the Connected Component whose bounding box has the smallest distance to the
        ground-truth expert state. Ties are broken by preferring the candidate that is a
        predecessor of the node already selected at ts+1 (i.e. graph-connected to the
        already-decided part of the trajectory); if still tied, the first candidate by id
        is used. After the full backward walk, the dataframe is cleaned up the same way as
        before (corridor-switch / outlier removal), so any residual inconsistency (the
        expert momentarily switching corridors, isolated outlier nodes) is caught there
        rather than inside the per-timestep tie-break.

    :param df: DataFrame containing scenario information, including bounding box corner
        positions, driving corridor membership, and Predecessors/Successors per node.
    :param heuristic: "area" or "trajectory".
    :param expert_trajectory_ground_truth: Expert trajectory in the same coordinate frame
        as the dataframe's bounding boxes (required for heuristic="trajectory").
    :return: heuristic="area" -> corridor id (str), as before.
             heuristic="trajectory" -> (cleaned_df, should_save) tuple.
    """
    print("=====Deciding the expert trajectory of the Connected Component Graph=====")
    verbose = config.verbose

    if heuristic == "area":
        # --- unchanged from before ---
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
                    if verbose:
                        print(f"\tCorridor {corridor} has a larger area than {corridor_current_max_area}")
                    sum_tot_area_corridor = sum(tot_areas)
                    sum_total_area_bb_corridor = sum(tot_areas_bb)
                    corridor_current_max_area = corridor
                    corridor_current_max_area_bb = corridor

                elif (sum(tot_areas) > sum_total_area_corridor) and (sum(tot_areas_bb) < sum_total_area_bb_corridor):
                    print(
                        f"Discrepancy!!! The corridor {corridor} has a larger area than {corridor_current_max_area} when summing up the area of the ReachNodes, but not when building a bounding box around the ReachNodes"
                    )
                    print(
                        "\tThe area of the BoundingBox around the ReachNodes is used when determining the expert trajectory."
                        f"\n\tTherefore {corridor_current_max_area} remains as the expert trajectory."
                    )
                    sum_tot_area_corridor = sum(tot_areas)
                    corridor_current_max_area = corridor
                elif (sum(tot_areas) < sum_total_area_corridor) and (sum(tot_areas_bb) > sum_total_area_bb_corridor):
                    print(
                        f"Discrepancy!!! The corridor {corridor} has a larger area than {corridor_current_max_area} when building a bounding box around the ReachNodes but not when summing up the area of the ReachNodes"
                    )
                    print(
                        "The area of the BoundingBox around the ReachNodes is used when determining the expert trajectory,"
                    )
                    sum_total_area_bb_corridor = sum(tot_areas_bb)
                    corridor_current_max_area_bb = corridor

                elif sum(tot_areas) == sum_tot_area_corridor:
                    print(
                        f"The Corridors {corridor_current_max_area} and {corridor} have the same total ReachNode area, this does not impact the choice of expert trajectory"
                    )
                elif sum(tot_areas_bb) == sum_total_area_bb_corridor:
                    print(
                        f"The Corridors {corridor_current_max_area} and {corridor} have the same total Bounding box area, {corridor_current_max_area} is chosen as the expert trajectory"
                    )
                else:
                    if verbose:
                        print(f"\tCorridor {corridor} has a smaller area than {corridor_current_max_area}")

            df.loc[df[corridor_current_max_area_bb] == 1, "Expert_trajectory"] = 1
            return corridor_current_max_area

    elif heuristic == "trajectory":
        if not expert_trajectory_ground_truth:
            raise ValueError('No ground truth trajectory given to decide expert trajectories in mode "trajectory"')

        if "Expert_trajectory" not in df.columns:
            df["Expert_trajectory"] = 0
            df["Traj_Distance_to_Comp"] = float("inf")

            # Walk BACKWARD: last timestep (closest to the known final expert state) first.
            timesteps = sorted(df["Timestep"].unique(), reverse=True)

            next_chosen_id = None  # component chosen at ts+1, already fixed since we're going backward

            for ts in timesteps:
                if verbose:
                    print(f"\tChecking expert corridor for Timestep {ts}")

                state_gt = expert_trajectory_ground_truth.state_at_time_step(ts)

                try:
                    p_lon = state_gt.position[0]
                    p_lat = state_gt.position[1]
                except Exception:
                    print(
                        f"Ego vehicle has only trajectory of {len(expert_trajectory_ground_truth.state_list)} timesteps and we search for timestep {ts}."
                    )
                    continue

                state_point = (p_lon, p_lat)
                df_at_ts = df[df["Timestep"] == ts]

                closest_distance = float("inf")
                candidates = []  # (component_id, distance, successors_set)

                for conncomp_id, row in df_at_ts.iterrows():
                    # only decide based on the position information, not the velocity information
                    bbox_mins = (row["p_lon_min_bb"], row["p_lat_min_bb"])
                    bbox_maxs = (row["p_lon_max_bb"], row["p_lat_max_bb"])

                    distance = _calculate_distance_to_bounding_box(state_point, bbox_mins, bbox_maxs)
                    df.loc[conncomp_id, "Traj_Distance_to_Comp"] = distance

                    successors = set(_as_list(row["Successor"]))
                    candidates.append((conncomp_id, distance, successors))

                    if distance < closest_distance:
                        closest_distance = distance

                if not candidates:
                    raise ValueError(f"No connected component found at timestep {ts}")

                # Rule 1: smallest distance wins
                closest_candidates = [c for c in candidates if c[1] == closest_distance]

                if len(closest_candidates) == 1:
                    best_id = closest_candidates[0][0]
                    tie_note = ""
                else:
                    # Rule 2: on a tie, prefer the candidate that is a predecessor of the
                    # node we already chose at ts+1 (i.e. its Successors include next_chosen_id)
                    connected_candidates = [
                        c for c in closest_candidates if next_chosen_id is not None and next_chosen_id in c[2]
                    ]

                    if connected_candidates:
                        best_id = sorted(connected_candidates, key=lambda c: c[0])[0][0]
                        tie_note = " (tie broken via connection to already-chosen successor)"
                    else:
                        # Rule 3: still tied (or no successor info yet, e.g. very first
                        # timestep processed) -> take the first candidate
                        best_id = sorted(closest_candidates, key=lambda c: c[0])[0][0]
                        tie_note = " (tie broken by taking first candidate)"

                df.loc[best_id, "Expert_trajectory"] = 1
                next_chosen_id = best_id

                if verbose:
                    print(
                        f"\tConnected component {best_id} chosen for timestep {ts} "
                        f"(distance: {closest_distance:.4f}, {len(closest_candidates)} candidates tied){tie_note}"
                    )
            main_corridor, _, _ = _get_main_corridor(df)
            return main_corridor
    return None


def _get_main_corridor(df):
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

    return main_corridor, total_expert_points, corridor_timestep_counts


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
    corridor_columns = [col for col in df.columns if "Corridor" in col]

    # Get all expert trajectory rows
    main_corridor, total_expert_points, corridor_timestep_counts = _get_main_corridor(df)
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
