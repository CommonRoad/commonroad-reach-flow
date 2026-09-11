import itertools
import math
from pathlib import Path

import matplotlib.patches as mpatches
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


# ================================================================
# CONNECTED-COMPONENT BOUNDING BOX HELPERS
# (shared between the single-scenario plot and the per-timestep plot)
# ================================================================

_CONN_COMP_BB_COLUMNS = [
    "p_lon_max_bb_cartesian",
    "p_lon_min_bb_cartesian",
    "p_lat_max_bb_cartesian",
    "p_lat_min_bb_cartesian",
]


def _check_conn_comp_columns(conn_comp, extra_required=()):
    required_columns = list(_CONN_COMP_BB_COLUMNS) + list(extra_required)

    missing = [column for column in required_columns if column not in conn_comp.columns]

    if missing:
        raise ValueError(f"Missing columns in ConnCompGraph parquet: {missing}")


def _bb_bounds_from_row(row, normalized, scale):
    """
    Extract (x_min, x_max, y_min, y_max) from one connected-component
    row, applying normalization if requested. Returns None if the box
    is invalid (NaN bounds).
    """

    x_min = row["p_lon_min_bb_cartesian"]
    x_max = row["p_lon_max_bb_cartesian"]

    y_min = row["p_lat_min_bb_cartesian"]
    y_max = row["p_lat_max_bb_cartesian"]

    if pd.isna(x_min) or pd.isna(x_max):
        return None

    if pd.isna(y_min) or pd.isna(y_max):
        return None

    if normalized:
        x_min /= scale
        x_max /= scale
        y_min /= scale
        y_max /= scale

    return (x_min, x_max, y_min, y_max)


def _rect_intersection(bounds_a, bounds_b):
    """
    Axis-aligned intersection of two (x_min, x_max, y_min, y_max)
    boxes. Returns None if they don't overlap (or only touch).
    """

    x_min = max(bounds_a[0], bounds_b[0])
    x_max = min(bounds_a[1], bounds_b[1])

    y_min = max(bounds_a[2], bounds_b[2])
    y_max = min(bounds_a[3], bounds_b[3])

    if x_max > x_min and y_max > y_min:
        return (x_min, x_max, y_min, y_max)

    return None


def _rect_overlap_percentage(bounds_a, bounds_b):
    """
    Compute the overlap between two axis-aligned bounding boxes as
    Intersection over Union (IoU).

    Returns:
        float: overlap percentage from 0 to 100.
               100% means the boxes are exactly identical.
    """
    overlap = _rect_intersection(bounds_a, bounds_b)

    if overlap is None:
        return 0.0

    # Areas of the two boxes
    area_a = (bounds_a[1] - bounds_a[0]) * (bounds_a[3] - bounds_a[2])
    area_b = (bounds_b[1] - bounds_b[0]) * (bounds_b[3] - bounds_b[2])

    # Area of their intersection
    overlap_area = (overlap[1] - overlap[0]) * (overlap[3] - overlap[2])

    union_area = area_a + area_b - overlap_area

    if union_area <= 0:
        return 0.0

    return 100.0 * overlap_area / union_area


def _draw_conn_comp_box(ax, row, normalized, scale, color=None, label=None, linewidth=1.2, alpha=0.8, zorder=3):
    """
    Draw a single connected-component bounding box (one row of the
    conn_comp dataframe) onto `ax`. Returns True if the box was drawn,
    False if it was skipped (invalid / NaN box).
    """

    bounds = _bb_bounds_from_row(row, normalized, scale)

    if bounds is None:
        return False

    x_min, x_max, y_min, y_max = bounds

    xs = [x_min, x_max, x_max, x_min, x_min]
    ys = [y_min, y_min, y_max, y_max, y_min]

    ax.plot(
        xs,
        ys,
        linewidth=linewidth,
        alpha=alpha,
        color=color,
        label=label if label is not None else "_nolegend_",
        zorder=zorder,
    )

    return True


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

    _check_conn_comp_columns(conn_comp)

    print(f"Number of connected components: {len(conn_comp)}")

    first_box = True

    for _, row in conn_comp.iterrows():
        drawn = _draw_conn_comp_box(
            ax,
            row,
            normalized=normalized,
            scale=scale,
            label=("connected component bounding box" if first_box else None),
        )

        if drawn:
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


# ================================================================
# NEW: ONE SUBPLOT PER TIMESTEP, SHOWING CONNECTED-COMPONENT OVERLAP
# ================================================================


def _plot_conn_comps_for_timestep(
    ax,
    timestep,
    conn_comp_ts,
    road_network_coordinates=None,
    normalized=False,
    scale=1.0,
    show_road_network=True,
    cmap_name="tab20",
    fill_alpha=0.25,
    hatch_pattern="///",
    hatch_color="black",
):
    """
    Plot every connected-component bounding box belonging to a single
    timestep onto `ax`, each filled with its own (semi-transparent)
    color. Any region where two or more boxes overlap is additionally
    outlined and filled with a hatch pattern, so overlaps are obvious
    even when many components are drawn at once.
    """

    # Optional faint road network for spatial context.
    if show_road_network and road_network_coordinates is not None:
        coords = road_network_coordinates

        if normalized:
            coords = coords / scale

        for polyline in coords:
            if polyline.shape[0] < 2:
                continue

            if not polyline.any():
                continue

            ax.plot(
                polyline[:, 0],
                polyline[:, 1],
                color="grey",
                linewidth=0.6,
                alpha=0.4,
                zorder=1,
                label="_nolegend_",
            )

    cmap = plt.get_cmap(cmap_name)

    n_rows = len(conn_comp_ts)

    # ============================================================
    # DRAW EACH BOX (filled + outlined), COLLECTING VALID BOUNDS
    # ============================================================

    all_bounds = []

    for i, (_, row) in enumerate(conn_comp_ts.iterrows()):
        bounds = _bb_bounds_from_row(row, normalized=normalized, scale=scale)

        if bounds is None:
            continue

        color = cmap(i % cmap.N)

        x_min, x_max, y_min, y_max = bounds

        rect = mpatches.Rectangle(
            (x_min, y_min),
            x_max - x_min,
            y_max - y_min,
            facecolor=color,
            edgecolor=color,
            linewidth=1.6,
            alpha=fill_alpha,
            zorder=3,
        )
        ax.add_patch(rect)

        # Redraw a fully-opaque outline on top so borders stay crisp
        # even though the fill is transparent.
        ax.plot(
            [x_min, x_max, x_max, x_min, x_min],
            [y_min, y_min, y_max, y_max, y_min],
            color=color,
            linewidth=1.6,
            alpha=1.0,
            zorder=4,
            label="_nolegend_",
        )

        all_bounds.append(bounds)

    n_drawn = len(all_bounds)

    # ============================================================
    # HATCH EVERY PAIRWISE OVERLAP REGION + CALCULATE OVERLAP %
    # ============================================================

    n_overlaps = 0
    overlap_percentages = []
    first_overlap = True

    for pair_idx, (bounds_a, bounds_b) in enumerate(
        itertools.combinations(all_bounds, 2),
        start=1,
    ):
        overlap = _rect_intersection(bounds_a, bounds_b)

        if overlap is None:
            continue

        overlap_percentage = _rect_overlap_percentage(
            bounds_a,
            bounds_b,
        )

        overlap_percentages.append(overlap_percentage)

        x_min, x_max, y_min, y_max = overlap

        overlap_rect = mpatches.Rectangle(
            (x_min, y_min),
            x_max - x_min,
            y_max - y_min,
            facecolor="none",
            edgecolor=hatch_color,
            hatch=hatch_pattern,
            linewidth=0.6,
            zorder=6,
            label=("overlap" if first_overlap else None),
        )
        ax.add_patch(overlap_rect)

        n_overlaps += 1
        first_overlap = False

    ax.set_aspect("equal", adjustable="box")

    title = f"t = {timestep}  ({n_drawn}/{n_rows} comps"

    if n_overlaps:
        mean_overlap = np.mean(overlap_percentages)
        max_overlap = np.max(overlap_percentages)

        title += f", {n_overlaps} overlaps" f", mean IoU={mean_overlap:.1f}%" f", max IoU={max_overlap:.1f}%)"
    else:
        title += ")"

    ax.set_title(title, fontsize=9)

    ax.tick_params(axis="both", labelsize=6)

    ax.grid(True, alpha=0.2)


def plot_conn_comps_by_timestep(
    folder: str | Path,
    scenario_name: str,
    save_path: str | Path | None = None,
    show: bool = True,
    normalized: bool = False,
    ncols: int = 4,
    subplot_size: tuple[float, float] = (4.5, 4.5),
    show_road_network: bool = True,
    timestep_column: str = "Timestep",
):
    """
    Plot connected components one subplot per timestep, all combined
    into a single large figure, to visually inspect the overlap of
    connected components within each timestep.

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

    normalized:
        If True, divide all positions by the scenario's road-network
        position scale (same scale used elsewhere in this module).

    ncols:
        Number of subplot columns in the grid.

    subplot_size:
        (width, height) in inches for each individual subplot.

    show_road_network:
        If True, draw the (faint) road network in every subplot for
        spatial context.

    timestep_column:
        Name of the column in the ConnCompGraph parquet holding the
        timestep of each connected component. Defaults to "Timestep".
    """

    (
        _obstacles,
        _planning_problem,
        road_network,
        conn_comp,
    ) = load_scenario(
        folder,
        scenario_name,
    )

    if timestep_column not in conn_comp.columns:
        raise ValueError(
            f"Column '{timestep_column}' not found in ConnCompGraph parquet. "
            f"Available columns: {list(conn_comp.columns)}"
        )

    _check_conn_comp_columns(conn_comp, extra_required=[timestep_column])

    # ============================================================
    # POSITION SCALE (only needed if normalizing)
    # ============================================================

    if normalized:
        pos_scale = compute_pos_scale(road_network["coordinates"])
        print(f"Scenario position scale: {pos_scale}")
    else:
        pos_scale = 1.0

    road_network_coordinates = None

    if show_road_network:
        road_network_coordinates = _prepare_coordinates(road_network["coordinates"])

    # ============================================================
    # ONE SUBPLOT PER TIMESTEP
    # ============================================================

    timesteps = sorted(conn_comp[timestep_column].dropna().unique())

    n_timesteps = len(timesteps)

    if n_timesteps == 0:
        raise ValueError(f"No timesteps found in column '{timestep_column}'.")

    ncols = min(ncols, n_timesteps)
    nrows = math.ceil(n_timesteps / ncols)

    fig, axes = plt.subplots(
        nrows,
        ncols,
        figsize=(subplot_size[0] * ncols, subplot_size[1] * nrows),
        squeeze=False,
    )

    axes_flat = axes.flatten()

    for ax, timestep in zip(axes_flat, timesteps):
        conn_comp_ts = conn_comp[conn_comp[timestep_column] == timestep]

        _plot_conn_comps_for_timestep(
            ax=ax,
            timestep=timestep,
            conn_comp_ts=conn_comp_ts,
            road_network_coordinates=road_network_coordinates,
            normalized=normalized,
            scale=pos_scale,
            show_road_network=show_road_network,
        )

    # Hide any unused subplot axes (grid may be larger than n_timesteps).
    for ax in axes_flat[n_timesteps:]:
        ax.axis("off")

    fig.suptitle(
        f"Connected components per timestep\n{scenario_name}"
        + (f" (normalized, pos_scale={pos_scale:.4f})" if normalized else ""),
        fontsize=14,
    )

    fig.tight_layout(rect=[0, 0, 1, 0.97])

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
            dpi=300,
            bbox_inches="tight",
        )

    if show:
        plt.show()

    return fig, axes


if __name__ == "__main__":
    folder = (
        "../../../data/trajectories/"
        "dataframes/"
        # "mona_csv_traj_static_costs_cartesian_planprob_enc_reachable_goal_region_cleaned_distance_adj_shape"
        "exiD_csv_traj_static_costs_cartesian_planprob_enc_reachable_goal_region"
    )

    scenario_name = "DEU_MerzenichRather-1_8410650_T-10799_ego10420"

    # plot_scenario(
    #     folder=folder,
    #     scenario_name=scenario_name,
    #     save_path=(f"../../../data/plots/checking_trainingdata/" f"{scenario_name}_plot.png"),
    #     show=True,
    #     normalization="both",
    # )

    # New: one subplot per timestep, showing conn-comp overlap
    plot_conn_comps_by_timestep(
        folder=folder,
        scenario_name=scenario_name,
        save_path=(f"../../../data/plots/checking_trainingdata/" f"{scenario_name}_conn_comps_by_timestep.png"),
        show=True,
        normalized=False,
        ncols=5,
    )
