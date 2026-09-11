from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import torch

from irl.utils.normalization import compute_pos_scale


def load_scenario(folder: str | Path, scenario_name: str):
    folder = Path(folder)

    obstacles_path = folder / f"{scenario_name}_Obstacles.pt"
    planning_problem_path = folder / f"{scenario_name}_PlanningProblem.pt"
    road_network_path = folder / f"{scenario_name}_RoadNetwork.pt"
    conn_comp_path = folder / f"{scenario_name}_ConnCompGraph.parquet"

    obstacles = torch.load(obstacles_path, map_location="cpu")
    planning_problem = torch.load(
        planning_problem_path,
        map_location="cpu",
    )
    road_network = torch.load(
        road_network_path,
        map_location="cpu",
    )
    conn_comp = pd.read_parquet(conn_comp_path)

    return (
        obstacles,
        planning_problem,
        road_network,
        conn_comp,
    )


def _prepare_coordinates(coordinates):
    """
    Convert road-network coordinates to:
        [num_polylines, num_points, 2]
    """
    coordinates = coordinates.detach().cpu().numpy()

    if coordinates.ndim == 2:
        if coordinates.shape[-1] % 2 != 0:
            raise ValueError(f"Unexpected road network shape: {coordinates.shape}")

        coordinates = coordinates.reshape(
            coordinates.shape[0],
            -1,
            2,
        )

    elif coordinates.ndim != 3 or coordinates.shape[-1] != 2:
        raise ValueError(f"Unexpected road network shape: {coordinates.shape}")

    return coordinates


def _plot_single_scenario(
    ax,
    scenario_name,
    obstacles,
    planning_problem,
    road_network,
    conn_comp,
    normalized=False,
    pos_scale=1.0,
):
    """
    Plot one scenario onto `ax`.

    If normalized=True, all position/size quantities are divided
    by the scenario's road-network position scale.
    """

    scale = pos_scale if normalized else 1.0

    # ============================================================
    # ROAD NETWORK
    # ============================================================

    coordinates = _prepare_coordinates(road_network["coordinates"])

    if normalized:
        coordinates = coordinates / scale

    print(f"Road network coordinates shape: {coordinates.shape}")

    for polyline in coordinates:
        # Ignore completely padded polylines
        if polyline.shape[0] < 2:
            continue

        if not polyline.any():
            continue

        ax.plot(
            polyline[:, 0],
            polyline[:, 1],
            color="grey",
            linewidth=1.0,
            alpha=0.7,
            label="_nolegend_",
        )

    # ============================================================
    # OBSTACLES
    # ============================================================

    initial_states = obstacles["initial_states"].detach().cpu().numpy().copy()

    shapes = obstacles["shapes"].detach().cpu().numpy().copy()

    valid = obstacles["valid"].detach().cpu().numpy()

    print(f"Obstacle initial_states shape: {initial_states.shape}")
    print(f"Obstacle shapes shape: {shapes.shape}")
    print(f"Number of valid obstacles: {valid.sum()}")

    # State representation:
    #
    # [time, p_lon, p_lat, ...]
    #
    # Therefore coordinates are columns 1 and 2.
    obstacle_xy = initial_states[:, 1:3]

    if normalized:
        obstacle_xy = obstacle_xy / scale

        # Shape representation:
        # [width, length]
        shapes = shapes / scale

    valid_xy = obstacle_xy[valid]

    if len(valid_xy) > 0:
        ax.scatter(
            valid_xy[:, 0],
            valid_xy[:, 1],
            s=35,
            marker="o",
            label="obstacle",
            zorder=5,
        )

    # Plot obstacle footprints from:
    #
    # [width, length] + center/orientation
    #
    # length is along orientation;
    # width is perpendicular.
    for i in range(shapes.shape[0]):
        if not valid[i]:
            continue

        shape = shapes[i]

        if shape.shape[-1] != 2 or not shape.any():
            continue

        width, length = float(shape[0]), float(shape[1])

        cx, cy = obstacle_xy[i]

        # Orientation is NOT normalized.
        orientation = float(initial_states[i, 5])

        c, s = np.cos(orientation), np.sin(orientation)

        local = np.array(
            [
                [-length / 2, -width / 2],
                [length / 2, -width / 2],
                [length / 2, width / 2],
                [-length / 2, width / 2],
                [-length / 2, -width / 2],
            ],
            dtype=np.float64,
        )

        rot = np.array(
            [
                [c, -s],
                [s, c],
            ]
        )

        corners = (rot @ local.T).T + np.array([cx, cy])

        ax.plot(
            corners[:, 0],
            corners[:, 1],
            linewidth=1.2,
            alpha=0.8,
            label=("obstacle shape" if i == 0 else "_nolegend_"),
            zorder=4,
        )

    # ============================================================
    # PLANNING PROBLEM
    # ============================================================

    initial_state = planning_problem["initial_state"].detach().cpu().numpy().reshape(-1).copy()

    print(f"Planning problem initial state: {initial_state}")

    pp_position = initial_state[1:3]

    if normalized:
        pp_position = pp_position / scale

    ax.scatter(
        pp_position[0],
        pp_position[1],
        s=120,
        marker="*",
        label="planning problem initial state",
        zorder=10,
    )

    # ============================================================
    # GOAL POSITION
    # ============================================================

    goal_position = planning_problem["goal_position"].detach().cpu().numpy().copy()

    print(f"Goal position shape: {goal_position.shape}")

    goal_position = goal_position.reshape(-1, 2)

    if normalized:
        goal_position = goal_position / scale

    ax.scatter(
        goal_position[:, 0],
        goal_position[:, 1],
        s=80,
        marker="x",
        label="goal position",
        zorder=10,
    )

    # ============================================================
    # GOAL EXTENT
    # ============================================================
    #
    # The current plotting code does not explicitly draw the goal
    # extent, but if you later do, it must also be divided by
    # pos_scale.
    #
    # goal_extent = planning_problem["goal_extent"].detach().cpu().numpy()
    # if normalized:
    #     goal_extent = goal_extent / scale

    # ============================================================
    # REFERENCE PATH
    # ============================================================

    reference_path = planning_problem["reference_path"].detach().cpu().numpy().copy()

    reference_path_mask = planning_problem["reference_path_mask"].detach().cpu().numpy()

    # Only use valid reference-path points
    reference_path = reference_path[reference_path_mask]

    if normalized:
        reference_path = reference_path / scale

    print(f"Reference path shape: {reference_path.shape}")

    if reference_path.shape[0] >= 2:
        ax.plot(
            reference_path[:, 0],
            reference_path[:, 1],
            linewidth=2.0,
            linestyle="--",
            label="reference path",
            zorder=6,
        )

    # ============================================================
    # CONNECTED COMPONENT BOUNDING BOXES
    # ============================================================

    required_columns = [
        "p_lon_max_bb_cartesian",
        "p_lon_min_bb_cartesian",
        "p_lat_max_bb_cartesian",
        "p_lat_min_bb_cartesian",
    ]

    missing = [column for column in required_columns if column not in conn_comp.columns]

    if missing:
        raise ValueError(f"Missing columns in ConnCompGraph parquet: {missing}")

    print(f"Number of connected components: {len(conn_comp)}")

    first_box = True

    for _, row in conn_comp.iterrows():
        x_min = row["p_lon_min_bb_cartesian"]
        x_max = row["p_lon_max_bb_cartesian"]

        y_min = row["p_lat_min_bb_cartesian"]
        y_max = row["p_lat_max_bb_cartesian"]

        # Skip invalid boxes
        if pd.isna(x_min) or pd.isna(x_max):
            continue

        if pd.isna(y_min) or pd.isna(y_max):
            continue

        if normalized:
            x_min /= scale
            x_max /= scale
            y_min /= scale
            y_max /= scale

        xs = [
            x_min,
            x_max,
            x_max,
            x_min,
            x_min,
        ]

        ys = [
            y_min,
            y_min,
            y_max,
            y_max,
            y_min,
        ]

        ax.plot(
            xs,
            ys,
            linewidth=1.2,
            alpha=0.8,
            label=("connected component bounding box" if first_box else "_nolegend_"),
            zorder=3,
        )

        first_box = False

    # ============================================================
    # FORMAT
    # ============================================================

    ax.set_aspect("equal", adjustable="box")

    ax.set_xlabel("p_lon" + (" (normalized)" if normalized else ""))
    ax.set_ylabel("p_lat" + (" (normalized)" if normalized else ""))

    title = f"{scenario_name}\n" + (f"Normalized (pos_scale={pos_scale:.4f})" if normalized else "Unnormalized")

    ax.set_title(title)

    ax.grid(True, alpha=0.2)

    ax.legend(
        loc="best",
        fontsize=9,
    )


def plot_scenario(
    folder: str | Path,
    scenario_name: str,
    save_path: str | Path | None = None,
    show: bool = True,
    normalization: str = "unnormalized",
):
    """
    Plot a scenario in unnormalized, normalized, or both forms.

    Parameters
    ----------
    folder:
        Folder containing the scenario files.

    scenario_name:
        Scenario name.

    save_path:
        Optional path for saving the figure.

    show:
        Whether to call plt.show().

    normalization:
        One of:

        "unnormalized"
            Plot only the original coordinates.

        "normalized"
            Plot only coordinates divided by the scenario's
            road-network position scale.

        "both"
            Plot unnormalized and normalized side-by-side.
    """

    if normalization not in {
        "unnormalized",
        "normalized",
        "both",
    }:
        raise ValueError("normalization must be one of " "'unnormalized', 'normalized', or 'both'")

    (
        obstacles,
        planning_problem,
        road_network,
        conn_comp,
    ) = load_scenario(
        folder,
        scenario_name,
    )

    # ============================================================
    # COMPUTE THE EXACT SAME POSITION SCALE AS THE ENVIRONMENT
    # ============================================================

    road_coordinates = road_network["coordinates"]

    pos_scale = compute_pos_scale(road_coordinates)

    print(f"Scenario position scale: {pos_scale}")

    # ============================================================
    # CREATE FIGURE
    # ============================================================

    if normalization == "both":
        fig, axes = plt.subplots(
            1,
            2,
            figsize=(28, 12),
        )

        ax_unnormalized, ax_normalized = axes

        _plot_single_scenario(
            ax=ax_unnormalized,
            scenario_name=scenario_name,
            obstacles=obstacles,
            planning_problem=planning_problem,
            road_network=road_network,
            conn_comp=conn_comp,
            normalized=False,
            pos_scale=pos_scale,
        )

        _plot_single_scenario(
            ax=ax_normalized,
            scenario_name=scenario_name,
            obstacles=obstacles,
            planning_problem=planning_problem,
            road_network=road_network,
            conn_comp=conn_comp,
            normalized=True,
            pos_scale=pos_scale,
        )

        fig.suptitle(
            f"Scenario coordinates\n{scenario_name}",
            fontsize=14,
        )

    else:
        fig, ax = plt.subplots(figsize=(14, 12))

        _plot_single_scenario(
            ax=ax,
            scenario_name=scenario_name,
            obstacles=obstacles,
            planning_problem=planning_problem,
            road_network=road_network,
            conn_comp=conn_comp,
            normalized=(normalization == "normalized"),
            pos_scale=pos_scale,
        )

    # ============================================================
    # SAVE
    # ============================================================

    if save_path is not None:
        save_path = Path(save_path)

        save_path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        fig.savefig(
            save_path,
            dpi=400,
            bbox_inches="tight",
        )

    if show:
        plt.show()

    return fig, ax if normalization != "both" else axes


if __name__ == "__main__":
    folder = (
        "../../../data/trajectories/"
        "dataframes/"
        "mona_csv_traj_static_costs_cartesian_planprob_enc_reachable_goal_region_cleaned_distance"
    )

    scenario_name = "DEU_MONAEast-2_138550_T-38699_ego19272"

    plot_scenario(
        folder=folder,
        scenario_name=scenario_name,
        save_path=(f"../../../data/plots/checking_trainingdata/" f"{scenario_name}_plot.png"),
        show=True,
        normalization="both",
    )
