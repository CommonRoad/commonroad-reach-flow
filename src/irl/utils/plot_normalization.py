from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Any, Iterable, Literal

import matplotlib.pyplot as plt
import numpy as np
from commonroad.scenario.scenario import Scenario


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


def _rotation_matrix(theta: float) -> np.ndarray:
    """Return the 2D rotation matrix used by the existing normalization code."""
    c = float(np.cos(-theta))
    s = float(np.sin(-theta))
    return np.array([[c, -s], [s, c]], dtype=np.float32)


def _normalize_points(points: np.ndarray, origin: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """Translate by ``origin`` and rotate by ``rotation``."""
    pts = np.asarray(points, dtype=np.float32)
    if pts.size == 0:
        return pts.reshape((-1, 2))

    pts = np.atleast_2d(pts)[..., :2].astype(np.float32)
    origin = np.asarray(origin, dtype=np.float32).reshape(2)
    return (rotation.dot((pts - origin).T)).T


def _state_position_array(state: Any) -> np.ndarray | None:
    position = getattr(state, "position", None)
    if position is None:
        return None
    arr = np.asarray(position, dtype=np.float32).reshape(-1)
    if arr.size < 2:
        return None
    return arr[:2]


def _trajectory_points_from_state_list(
    trajectory: Any,
    *,
    trajectory_frame: Literal["cartesian", "curvilinear"] = "cartesian",
    ccs: Any = None,
) -> np.ndarray | None:
    """Return a polyline of trajectory positions.

    If ``trajectory_frame`` is ``curvilinear``, the input is assumed to contain
    curvilinear ``(p_lon, p_lat)`` positions and ``ccs`` must be provided so the
    points can be converted back to Cartesian space for plotting.
    """
    if trajectory is None:
        return None

    state_list = getattr(trajectory, "state_list", None) or []
    points: list[np.ndarray] = []

    for state in state_list:
        point = _state_position_array(state)
        if point is None:
            continue

        if trajectory_frame == "curvilinear":
            if ccs is None:
                raise ValueError("ccs must be provided when plotting a curvilinear trajectory")
            try:
                point = np.asarray(ccs.convert_to_cartesian_coords(float(point[0]), float(point[1])), dtype=np.float32)
            except Exception:
                continue

        points.append(point)

    if len(points) < 2:
        return None

    return np.asarray(points, dtype=np.float32)


def _obstacle_shape_vertices(obstacle: Any) -> np.ndarray | None:
    """Extract a Cartesian outline from a CommonRoad obstacle if available."""
    shape = getattr(obstacle, "obstacle_shape", None)
    if shape is None and hasattr(obstacle, "occupancy_at_time"):
        initial_state = getattr(obstacle, "initial_state", None)
        time_step = getattr(initial_state, "time_step", 0) if initial_state is not None else 0
        occupancy = obstacle.occupancy_at_time(time_step)
        shape = occupancy.shape if occupancy is not None else None

    if shape is None:
        return None

    try:
        from irl.expert_trajectories import _shape_vertices_from_commonroad_shape

        vertices = _shape_vertices_from_commonroad_shape(shape)
    except Exception:
        vertices = None

    if vertices is None:
        return None

    vertices = np.asarray(vertices, dtype=np.float32)
    if vertices.ndim != 2 or vertices.shape[0] < 2:
        return None
    return vertices[:, :2]


def _extract_scene_obstacles(scenario: Any, same_direction_lanelet_ids: list[int]) -> list[dict[str, Any]]:
    obstacles: list[dict[str, Any]] = []
    for obstacle in list(getattr(scenario, "dynamic_obstacles", []) or []) + list(
        getattr(scenario, "static_obstacles", []) or []
    ):
        initial_state = getattr(obstacle, "initial_state", None)
        initial_position = _state_position_array(initial_state) if initial_state is not None else None
        if initial_position is None:
            continue

        if same_direction_lanelet_ids is not None:
            obstacle_lanelet_ids = scenario.lanelet_network.find_most_likely_lanelet_by_state([obstacle.initial_state])
            if not obstacle_lanelet_ids or not any(lid in same_direction_lanelet_ids for lid in obstacle_lanelet_ids):
                continue

        trajectory = None
        prediction = getattr(obstacle, "prediction", None)
        if prediction is not None:
            trajectory = getattr(prediction, "trajectory", None)

        obstacle_entry = {
            "obstacle": obstacle,
            "label": type(obstacle).__name__,
            "initial_position": initial_position,
            "shape_vertices": _obstacle_shape_vertices(obstacle),
            "trajectory_points": _trajectory_points_from_state_list(trajectory),
        }
        obstacles.append(obstacle_entry)

    return obstacles


def _extract_road_network_polylines(
    scenario: Scenario,
    initial_position: np.ndarray,
    same_direction_lanelet_ids: list[int],
    *,
    sp: int,
    sl: int,
    dl: int,
) -> np.ndarray | None:
    # fig, ax = plt.subplots()
    # draw_params = MPDrawParams()
    # draw_params.time_begin = 0
    # rnd = MPRenderer(draw_params, ax=ax)
    # scenario.draw(rnd)
    # rnd.render()

    try:
        from irl.expert_trajectories import _extract_polylines_from_lanelet_network

        road_network = _extract_polylines_from_lanelet_network(
            scenario,
            initial_position,
            same_direction_lanelet_ids=same_direction_lanelet_ids,
            sp=sp,
            sl=sl,
            dl=dl,
            ccs=None,
        )
    except Exception:
        return None

    if road_network is None:
        return None

    coords = np.asarray(road_network["coordinates"], dtype=np.float32)
    if coords.ndim != 2 or coords.shape[1] % 2 != 0:
        return None

    return coords.reshape((coords.shape[0], coords.shape[1] // 2, 2))


def _transform_polylines(
    polylines: np.ndarray | None, origin: np.ndarray, rotation: np.ndarray | None
) -> np.ndarray | None:
    if polylines is None:
        return None

    transformed = np.asarray(polylines, dtype=np.float32).copy()
    if rotation is None:
        return transformed

    for i in range(transformed.shape[0]):
        transformed[i] = _normalize_points(transformed[i], origin, rotation)
    return transformed


def _plot_polyline_set(
    ax: plt.Axes,
    polylines: np.ndarray | None,
    *,
    color: str,
    alpha: float,
    linewidth: float,
    label: str,
) -> None:
    if polylines is None:
        return

    first = True
    for polyline in polylines:
        polyline = np.asarray(polyline, dtype=np.float32)
        if polyline.ndim != 2 or polyline.shape[0] < 2:
            continue
        if np.allclose(polyline, 0.0):
            continue
        ax.plot(
            polyline[:, 0],
            polyline[:, 1],
            color=color,
            alpha=alpha,
            linewidth=linewidth,
            label=label if first else None,
        )
        first = False


def _plot_obstacles(
    ax: plt.Axes,
    obstacles: Iterable[dict[str, Any]],
    *,
    origin: np.ndarray,
    rotation: np.ndarray | None,
    label_prefix: str = "Obstacle",
) -> None:
    color_cycle = plt.get_cmap("tab20")(np.linspace(0.0, 1.0, 20))
    for index, obstacle in enumerate(obstacles):
        color = color_cycle[index % len(color_cycle)]

        initial_position = np.asarray(obstacle["initial_position"], dtype=np.float32)
        shape_vertices = obstacle.get("shape_vertices")
        trajectory_points = obstacle.get("trajectory_points")

        if rotation is not None:
            initial_position = _normalize_points(initial_position[np.newaxis, :], origin, rotation)[0]
            if shape_vertices is not None:
                shape_vertices = _normalize_points(shape_vertices, origin, rotation)
            if trajectory_points is not None:
                trajectory_points = _normalize_points(trajectory_points, origin, rotation)

        ax.scatter(
            initial_position[0],
            initial_position[1],
            s=18,
            color=color,
            marker="o",
            edgecolors="black",
            linewidths=0.4,
            alpha=0.95,
            label=f"{label_prefix} start" if index == 0 else None,
        )

        if trajectory_points is not None and trajectory_points.shape[0] >= 2:
            ax.plot(
                trajectory_points[:, 0],
                trajectory_points[:, 1],
                color=color,
                linestyle="--",
                linewidth=1.0,
                alpha=0.7,
                label=f"{label_prefix} trajectory" if index == 0 else None,
            )


def _plot_state_marker(
    ax: plt.Axes,
    state: Any,
    *,
    origin: np.ndarray,
    rotation: np.ndarray | None,
    color: str = "gold",
    edge_color: str = "black",
    marker: str = "*",
    size: float = 90,
    arrow_color: str = "goldenrod",
    label: str = "state",
    zorder: int = 6,
) -> None:
    position = _state_position_array(state)
    if position is None:
        return

    orientation = float(getattr(state, "orientation", 0.0) or 0.0)
    heading = np.array([np.cos(orientation), np.sin(orientation)], dtype=np.float32)
    arrow_length = 5.0

    if rotation is not None:
        position = _normalize_points(position[np.newaxis, :], origin, rotation)[0]
        heading = rotation.dot(heading)

    ax.scatter(
        position[0],
        position[1],
        s=size,
        color=color,
        marker=marker,
        edgecolors=edge_color,
        linewidths=0.8,
        zorder=zorder,
        label=label,
    )
    ax.quiver(
        position[0],
        position[1],
        heading[0],
        heading[1],
        angles="xy",
        scale_units="xy",
        scale=1.0 / arrow_length,
        color=arrow_color,
        width=0.004,
        zorder=zorder,
    )


def _plot_expert_state(
    ax: plt.Axes, expert_initial_state: Any, *, origin: np.ndarray, rotation: np.ndarray | None
) -> None:
    _plot_state_marker(
        ax,
        expert_initial_state,
        origin=origin,
        rotation=rotation,
        color="gold",
        marker="*",
        size=90,
        arrow_color="goldenrod",
        label="expert initial state",
        zorder=6,
    )


def _finish_axes(ax: plt.Axes, title: str) -> None:
    ax.set_title(title)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.2)
    ax.legend(loc="best", fontsize=8)


def _goal_region_vertices(goal_region: Any) -> list[np.ndarray]:
    """Extract Cartesian polygon vertices for each goal state's position shape."""
    polygons: list[np.ndarray] = []
    if goal_region is None:
        return polygons

    for gstate in getattr(goal_region, "state_list", []) or []:
        shape = getattr(gstate, "position", None)
        if shape is None:
            continue
        try:
            from irl.expert_trajectories import _shape_vertices_from_commonroad_shape

            vertices = _shape_vertices_from_commonroad_shape(shape)
        except Exception:
            vertices = None
        if vertices is None:
            continue
        vertices = np.asarray(vertices, dtype=np.float32)
        if vertices.ndim == 2 and vertices.shape[0] >= 3:
            polygons.append(vertices[:, :2])
    return polygons


def _plot_goal_region(
    ax: plt.Axes,
    goal_region: Any,
    *,
    origin: np.ndarray,
    rotation: np.ndarray | None,
    label: str = "goal region",
) -> None:
    polygons = _goal_region_vertices(goal_region)
    for index, polygon in enumerate(polygons):
        if rotation is not None:
            polygon = _normalize_points(polygon, origin, rotation)
        patch = plt.Polygon(
            polygon,
            closed=True,
            facecolor="limegreen",
            edgecolor="darkgreen",
            alpha=0.35,
            linewidth=1.5,
            zorder=5,
            label=label if index == 0 else None,
        )
        ax.add_patch(patch)


def _plot_reference_path(
    ax: plt.Axes,
    reference_path: Any,
    *,
    origin: np.ndarray,
    rotation: np.ndarray | None,
    label: str = "reference path",
) -> None:
    if reference_path is None:
        return
    path = np.asarray(reference_path, dtype=np.float32)
    if path.ndim != 2 or path.shape[0] < 2 or path.shape[1] < 2:
        return
    path = path[:, :2]
    if rotation is not None:
        path = _normalize_points(path, origin, rotation)
    ax.plot(
        path[:, 0],
        path[:, 1],
        color="royalblue",
        linewidth=1.6,
        linestyle="-.",
        alpha=0.9,
        zorder=4,
        label=label,
    )


def plot_before_after_normalization(
    scenario: Any,
    expert_initial_state: Any,
    expert_trajectory_ground_truth: Any | None = None,
    ccs: Any = None,
    *,
    planning_problem: Any | None = None,
    reference_path: Any | None = None,
    expert_trajectory_frame: Literal["cartesian", "curvilinear"] = "cartesian",
    sp: int = 10,
    sl: int = 128,
    dl: int = 256,
    figsize: tuple[float, float] = (18.0, 8.0),
    save_path: str | Path | None = None,
    scenario_name: str | None = None,
    show: bool = False,
) -> tuple[plt.Figure, np.ndarray]:
    """Plot the scenario before and after the same normalization used in the data export.

    The left panel shows the original Cartesian coordinates. The right panel shows the
    road network, obstacles, and optional expert trajectory transformed by the exact
    translation + rotation around ``expert_initial_state`` that is currently used in
    ``src/irl/expert_trajectories.py``.

    If ``planning_problem`` is provided, its initial state and goal region (position
    shape only) are plotted alongside the scenario. If ``reference_path`` is provided
    (an (N, 2) array), it is plotted as a polyline.

    If ``expert_trajectory_frame`` is ``"curvilinear"``, the trajectory positions are
    interpreted as ``(p_lon, p_lat)`` and are converted back to Cartesian coordinates via
    ``ccs`` before plotting.
    """
    if expert_initial_state is None:
        raise ValueError("expert_initial_state is required for normalization")

    origin = np.asarray(getattr(expert_initial_state, "position", None), dtype=np.float32).reshape(-1)
    if origin.size < 2:
        raise ValueError("expert_initial_state.position must contain at least two coordinates")
    origin = origin[:2]

    yaw = float(getattr(expert_initial_state, "orientation", 0.0) or 0.0)
    rotation = _rotation_matrix(yaw)

    same_direction_lanelet_ids = _get_same_direction_lanelet_ids(scenario.lanelet_network, expert_initial_state)

    road_network = _extract_road_network_polylines(
        scenario, origin, same_direction_lanelet_ids=same_direction_lanelet_ids, sp=sp, sl=sl, dl=dl
    )
    road_network_norm = _transform_polylines(road_network, origin, rotation)
    obstacles = _extract_scene_obstacles(scenario, same_direction_lanelet_ids=same_direction_lanelet_ids)

    trajectory_raw = None
    if expert_trajectory_ground_truth is not None:
        trajectory_raw = _trajectory_points_from_state_list(
            expert_trajectory_ground_truth, trajectory_frame=expert_trajectory_frame, ccs=ccs
        )

    planning_problem_initial_state = (
        getattr(planning_problem, "initial_state", None) if planning_problem is not None else None
    )
    goal_region = getattr(planning_problem, "goal", None) if planning_problem is not None else None

    fig, axes = plt.subplots(1, 2, figsize=figsize, constrained_layout=True)
    ax_before, ax_after = axes

    # Before normalization
    _plot_polyline_set(ax_before, road_network, color="0.45", alpha=0.85, linewidth=1.0, label="road network")
    _plot_obstacles(ax_before, obstacles, origin=origin, rotation=None)
    _plot_expert_state(ax_before, expert_initial_state, origin=origin, rotation=None)
    _plot_goal_region(ax_before, goal_region, origin=origin, rotation=None)
    _plot_reference_path(ax_before, reference_path, origin=origin, rotation=None)
    if planning_problem_initial_state is not None:
        _plot_state_marker(
            ax_before,
            planning_problem_initial_state,
            origin=origin,
            rotation=None,
            color="deepskyblue",
            marker="P",
            size=80,
            arrow_color="dodgerblue",
            label="planning problem initial state",
            zorder=6,
        )
    if trajectory_raw is not None:
        ax_before.plot(
            trajectory_raw[:, 0],
            trajectory_raw[:, 1],
            color="crimson",
            linewidth=2.0,
            label="expert trajectory",
            zorder=7,
        )
    _finish_axes(ax_before, "Before normalization")

    # After normalization
    _plot_polyline_set(ax_after, road_network_norm, color="0.45", alpha=0.85, linewidth=1.0, label="road network")
    _plot_obstacles(ax_after, obstacles, origin=origin, rotation=rotation)
    _plot_expert_state(ax_after, expert_initial_state, origin=origin, rotation=rotation)
    _plot_goal_region(ax_after, goal_region, origin=origin, rotation=rotation)
    _plot_reference_path(ax_after, reference_path, origin=origin, rotation=rotation)
    if planning_problem_initial_state is not None:
        _plot_state_marker(
            ax_after,
            planning_problem_initial_state,
            origin=origin,
            rotation=rotation,
            color="deepskyblue",
            marker="P",
            size=80,
            arrow_color="dodgerblue",
            label="planning problem initial state",
            zorder=6,
        )
    if trajectory_raw is not None:
        trajectory_norm = _normalize_points(trajectory_raw, origin, rotation)
        ax_after.plot(
            trajectory_norm[:, 0],
            trajectory_norm[:, 1],
            color="crimson",
            linewidth=2.0,
            label="expert trajectory",
            zorder=7,
        )
    _finish_axes(ax_after, "After normalization")

    fig.suptitle(f"Scenario Coordinatesystem Normalization\n{scenario_name}", fontsize=18)

    if save_path is not None:
        if ".png" in save_path:
            save_path = save_path.replace(".png", ".svg")
        save_path = Path(save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_path, dpi=400, format="svg", bbox_inches="tight")

    if show:
        plt.show()

    return fig, axes


__all__ = [
    "plot_before_after_normalization",
    "_normalize_points",
    "_rotation_matrix",
]
