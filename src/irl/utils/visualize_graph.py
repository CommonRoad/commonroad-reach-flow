"""
Used for visualization of ComponentGraph from csv/parquet files
    NB: Initially written by AI, before modifications
Created on 17.10.25
by: jokkus

Extended to visualize ReachGraph from CSV/parquet files
    NB: Initially written by AI, before modifications
Extended on 09.05.2026
by: daria
"""

import ast
import os
import re
from pathlib import Path

import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import networkx as nx
import numpy as np
import pandas as pd


def parse_list_column(value):
    """Parse string representation of list into actual list"""
    if pd.isna(value) or value == "[]":
        return []
    try:
        return ast.literal_eval(value)
    except Exception as e:
        print(e)
    return []


def _resolve_plots_root(plots_root=None):
    if plots_root is not None:
        return Path(plots_root)
    return Path(__file__).resolve().parents[3] / "data" / "plots"


def _draw_border_overlay(G, pos, node_ids, ax, color, node_size, linewidth=3.0, alpha=1.0, zorder=6):
    valid_nodes = [node for node in node_ids if node in G]
    if not valid_nodes:
        return

    artist = nx.draw_networkx_nodes(
        G,
        pos,
        nodelist=valid_nodes,
        node_color="none",
        node_size=node_size,
        edgecolors=color,
        linewidths=linewidth,
        alpha=alpha,
        ax=ax,
    )
    if artist is not None and hasattr(artist, "set_zorder"):
        artist.set_zorder(zorder)


def create_component_graph_from_dataframe_file(dataframe_file):
    """
    Create a directed graph where components are nodes and contain lists of nodes.
    NB currently only works with exactly 3 corridors

    Parameters:
    dataframe_file: path to CSV or Parquet file
    """
    path = Path(dataframe_file)

    # Read dataframe file
    if path.suffix == ".csv":
        df = pd.read_csv(path)
    elif path.suffix == ".parquet":
        df = pd.read_parquet(path)
    else:
        raise Exception("Invalid file type")

    # Clean column names (remove extra spaces)
    df.columns = df.columns.str.strip()

    # Collect column names matching "Corridor_{i}"
    corridor_columns = [col for col in df.columns if re.match(r"^Corridor_\d+$", col)]

    # Parse predecessor and successor columns
    df["Predecessor"] = df["Predecessor"].apply(parse_list_column)
    df["Successor"] = df["Successor"].apply(parse_list_column)

    # Create directed graph with components as nodes
    G = nx.DiGraph()

    # Group nodes by component
    component_data = {}
    for component in df["ConnComp_id"].unique():
        comp_df = df[df["ConnComp_id"] == component]

        # Get all nodes in this component
        nodes_in_comp = comp_df["Nodes_in_comp"]

        # Get corridor information (assuming all nodes in component share corridors)
        first_row = comp_df.iloc[0]
        corridors = []
        corridor_num = 1  # start counting corridors at 1, due to colour blending later (0 breaks code)
        for corridor in corridor_columns:
            if first_row[corridor] == 1:
                corridors.append(corridor_num)
            corridor_num += 1

        # Get timestep
        timestep = first_row["Timestep"]

        # Get areas
        p_area = first_row["p_area"]
        v_area = first_row["v_area"]
        tot_area = p_area + v_area

        # Get Expert_trajectory flag (if it exists in the dataframe)
        is_expert_trajectory = 0
        if "Expert_trajectory" in df.columns:
            is_expert_trajectory = int(first_row["Expert_trajectory"])

        component_data[component] = {
            "nodes": nodes_in_comp,
            "corridors": corridors,
            "timestep": timestep,
            "p_area": p_area,
            "v_area": v_area,
            "tot_area": tot_area,
            "expert_trajectory": is_expert_trajectory,
        }

        # Add component as node
        G.add_node(component, nodes=nodes_in_comp, corridors=corridors, timestep=timestep)

    # Add edges between components based on node connections
    for _, row in df.iterrows():
        current_component = row["ConnComp_id"]
        # current_node = row["ReachNode_id"]

        # Check successors to find connections to other components
        for succ in row["Successor"]:
            succ_rows = df[df["ConnComp_id"] == succ]
            if len(succ_rows) > 0:
                succ_component = succ_rows["ConnComp_id"].values[0]
                if succ_component != current_component:
                    # Add edge between components
                    G.add_edge(current_component, succ_component)

    return G, df, component_data


def get_node_color(corridors):
    """
    Generate color for node based on corridor membership.
    Single corridor: solid color
    Multiple corridors: blended color
    """
    import numpy as np

    corridor_colors = {
        1: np.array([1.00, 0.42, 0.42]),  # Soft Red
        2: np.array([0.31, 0.80, 0.77]),  # Soft Teal
        3: np.array([1.00, 0.90, 0.43]),  # Soft Yellow
        4: np.array([0.65, 0.45, 0.80]),  # Soft Purple
        5: np.array([0.40, 0.70, 0.40]),  # Soft Green
        6: np.array([0.90, 0.60, 0.50]),  # Soft Salmon
        7: np.array([0.40, 0.60, 0.80]),  # Soft Blue
        8: np.array([0.80, 0.50, 0.60]),  # Soft Pink
        9: np.array([0.50, 0.70, 0.50]),  # Soft Mint
        10: np.array([0.70, 0.60, 0.40]),  # Soft Khaki
        11: np.array([0.60, 0.40, 0.80]),  # Soft Violet
        12: np.array([0.80, 0.40, 0.40]),  # Soft Coral
        13: np.array([0.30, 0.75, 0.90]),  # Soft Sky Blue
        14: np.array([0.95, 0.65, 0.35]),  # Soft Peach / Orange
        15: np.array([0.55, 0.80, 0.60]),  # Soft Sage
        16: np.array([0.85, 0.55, 0.85]),  # Soft Orchid
        17: np.array([0.75, 0.75, 0.35]),  # Soft Olive
        18: np.array([0.45, 0.50, 0.70]),  # Soft Slate / Indigo
        19: np.array([0.90, 0.45, 0.65]),  # Soft Rose
        20: np.array([0.35, 0.75, 0.65]),  # Soft Seafoam
    }

    if len(corridors) == 0:
        return "#CCCCCC"  # Gray
    elif len(corridors) == 1:
        return corridor_colors[corridors[0]]
    else:
        # Blend colors for multiple corridors
        blended = np.mean([corridor_colors[c] for c in corridors], axis=0)
        return blended


def visualize_component_graph(
    G,
    df,
    component_data,
    figsize=(20, 12),
    folder_name="",
    scenario_name="",
    plots_root=None,
    close_figures=True,
    agent_component_ids=None,
    agent_border_color="#1f77b4",
):
    """
    Visualize the component graph with node labels.

    Parameters:
    G: NetworkX graph where nodes are components
    df: DataFrame with node information
    component_data: Dictionary with component details
    figsize: tuple for figure size
    folder_name: name of folder in base path. If folder name not given, scenario_name will be used
    scenario_name: name of scenario to include in plot file names
    """
    you_want_more_plots = False  # Bool if additional more detailed plots should be created

    if folder_name == "":
        folder_name = scenario_name

    # Create layout based on Timestep if available
    has_timestep = "Timestep" in df.columns or "timestep" in df.columns

    if has_timestep:
        # Group components by timestep
        timestep_groups = {}
        for comp in G.nodes():
            ts = component_data[comp]["timestep"]
            if ts not in timestep_groups:
                timestep_groups[ts] = []
            timestep_groups[ts].append(comp)

        pos = {}
        for timestep, comps in timestep_groups.items():
            x = timestep
            num_comps = len(comps)
            if num_comps == 1:
                y_positions = [0]
            else:
                y_positions = np.linspace(-num_comps / 2, num_comps / 2, num_comps)

            for i, comp in enumerate(comps):
                pos[comp] = (x, y_positions[i])
    else:
        # Fallback to spring layout
        pos = nx.spring_layout(G, k=3, iterations=50, seed=42)

    # Create node colors based on corridor membership
    node_colors = []
    node_linewidths = []
    node_edgecolors = []
    for comp in G.nodes():
        corridors = component_data[comp]["corridors"]
        node_colors.append(get_node_color(corridors))
        # Make border bold (linewidth=3) if Expert_trajectory is 1, else normal (linewidth=1)
        is_expert = component_data[comp].get("expert_trajectory", 0)
        node_linewidths.append(3.0 if is_expert else 1.0)
        # Make border black if Expert_trajectory is 1, else use default black
        node_edgecolors.append("black" if is_expert else "black")

    # Create figure with two subplots
    fig, ax1 = plt.subplots(1, 1, figsize=figsize)

    # ===== Plotting ====
    # ===== First PLOT: Component graph with simple labels =====
    ax1.set_title("Component Graph - Overview", fontsize=14, fontweight="bold")

    nx.draw_networkx_nodes(
        G,
        pos,
        node_color=node_colors,
        node_size=4000,
        linewidths=node_linewidths,
        edgecolors=node_edgecolors,
        alpha=0.9,
        ax=ax1,
    )
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax1
    )

    expert_component_ids = [comp for comp in G.nodes() if component_data[comp].get("expert_trajectory", 0)]
    _draw_border_overlay(G, pos, expert_component_ids, ax1, color="black", node_size=4300, linewidth=3.0, zorder=5)
    if agent_component_ids is not None:
        _draw_border_overlay(
            G,
            pos,
            agent_component_ids,
            ax1,
            color=agent_border_color,
            node_size=3800,
            linewidth=3.0,
            zorder=6,
        )

    # Simple labels for first plot (with nodes information)
    simple_labels = {}
    for comp in G.nodes():
        corridors = component_data[comp]["corridors"]
        corridor_str = ",".join(map(str, corridors)) if corridors else "-"
        nodes = component_data[comp]["nodes"].to_list()[0]

        # Format nodes list (truncate if too long for readability)
        if len(nodes) > 30:
            nodes = nodes[:27] + "..."

        simple_labels[comp] = f"C{comp}\n[{corridor_str}]\nN:{nodes}"

    nx.draw_networkx_labels(G, pos, simple_labels, font_size=9, font_weight="bold", ax=ax1)

    ax1.axis("off")
    # Create legend
    legend_elements = [
        mpatches.Patch(facecolor="#FF6B6B", label="Corridor 1"),
        mpatches.Patch(facecolor="#4ECDC4", label="Corridor 2"),
        mpatches.Patch(facecolor="#FFE66D", label="Corridor 3"),
        mpatches.Patch(facecolor="#CCCCCC", label="No Corridor"),
    ]
    ax1.legend(handles=legend_elements, loc="best", fontsize=14)

    plt.tight_layout()
    scenario_prefix = f"{scenario_name}_" if scenario_name else ""
    output_dir = _resolve_plots_root(plots_root) / folder_name
    output_dir.mkdir(parents=True, exist_ok=True)
    plt.savefig(output_dir / f"{scenario_prefix}component_network_graph.png", dpi=300, bbox_inches="tight")

    # ===== Second PLOT: Component graph with total area =====
    precision = 3  # floating point number precision
    node_labels_tot = {}
    tot_area_list = []
    for comp in G.nodes():
        tot_area = component_data[comp]["tot_area"]
        tot_area_list.append(tot_area)
        nodes = component_data[comp]["nodes"].to_list()[0]
        if len(nodes) > 25:
            nodes = str(nodes)[:22] + "..."
        node_labels_tot[comp] = f"C{comp}\n{tot_area:.{precision}f}\nN:{nodes}"

    # normalize
    tot_area_list = np.array(tot_area_list)
    if tot_area_list.max() > tot_area_list.min():
        tot_area_list = (
            (tot_area_list - tot_area_list.min()) / (tot_area_list.max() - tot_area_list.min())
        ) * 6000 + 1000  # Scaling Factor with minimum size
    else:
        tot_area_list = np.ones_like(tot_area_list) * 3000

    fig, ax_total = plt.subplots(1, 1, figsize=figsize)

    # Total area graph
    nx.draw_networkx_nodes(
        G,
        pos,
        node_color=node_colors,
        node_size=tot_area_list,
        linewidths=node_linewidths,
        edgecolors=node_edgecolors,
        alpha=0.9,
        ax=ax_total,
    )
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_total
    )
    nx.draw_networkx_labels(G, pos, node_labels_tot, font_size=9, font_weight="bold", ax=ax_total)
    ax_total.axis("off")
    ax_total.set_title("Component Graph - With area (p+v)", fontsize=15, fontweight="bold")
    ax_total.legend(handles=legend_elements, loc="best", fontsize=14)

    plt.tight_layout()
    plt.savefig(output_dir / f"{scenario_prefix}component_network_graph_area.png", dpi=300, bbox_inches="tight")

    if you_want_more_plots:
        # ===== PLOT: Detailed view with reach node information =====
        # Extract label relevant information
        node_labels = {}
        for comp in G.nodes():
            nodes = component_data[comp]["nodes"]
            corridors = component_data[comp]["corridors"]
            # Create label with component and its nodes
            corridor_str = ",".join(map(str, corridors)) if corridors else "-"
            node_labels[comp] = f"C{comp}\nCorr: [{corridor_str}]\n{nodes}"

        fig, ax2 = plt.subplots(1, 1, figsize=figsize)
        ax2.set_title("Component Graph - Detailed (with Node ids)", fontsize=14, fontweight="bold")

        nx.draw_networkx_nodes(
            G,
            pos,
            node_color=node_colors,
            node_size=2500,
            linewidths=node_linewidths,
            edgecolors=node_edgecolors,
            alpha=0.9,
            ax=ax2,
        )
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax2
        )
        nx.draw_networkx_labels(G, pos, node_labels, font_size=9, font_weight="bold", ax=ax2)

        ax2.axis("off")

        # Add legend
        ax2.legend(handles=legend_elements, loc="best", fontsize=14)

        plt.tight_layout()
        plt.savefig(
            f"../../../data/plots/{folder_name}/{scenario_prefix}component_network_graph_detail_nodes.png",
            dpi=300,
            bbox_inches="tight",
        )

        # ===== PLOT: Detailed view with area information =====
        fig = plt.figure(figsize=figsize)
        gs = fig.add_gridspec(2, 2)  # 2 rows, 2 columns

        # Top row: two subplots
        ax_p = fig.add_subplot(gs[0, 0])  # Top-left
        ax_v = fig.add_subplot(gs[0, 1])  # Top-right

        # Bottom row: one subplot spanning both columns
        ax_tot = fig.add_subplot(gs[1, :])  # Span both columns in the second row

        # Hide the unused bottom-right subplot (if needed)
        fig.delaxes(fig.add_subplot(gs[1, 1]))

        fig.suptitle("Component Graphs - Detailed (with area)", fontsize=14, fontweight="bold")

        # Extract area relevant information
        node_labels_p = {}
        node_labels_v = {}
        p_area_list = []
        v_area_list = []
        for comp in G.nodes():
            p_area = component_data[comp]["p_area"]
            p_area_list.append(p_area)
            v_area = component_data[comp]["v_area"]
            v_area_list.append(v_area)
            # Create labels with component and its area
            node_labels_p[comp] = f"C{comp}\n{p_area:.{precision}f}"
            node_labels_v[comp] = f"C{comp}\n{v_area:.{precision}f}"

        # Normalize lists
        p_area_list = np.array(p_area_list)
        v_area_list = np.array(v_area_list)
        p_area_list = (
            (p_area_list - p_area_list.min()) / (p_area_list.max() - p_area_list.min())
        ) * 2000  # Scaling Factor
        v_area_list = (
            (v_area_list - v_area_list.min()) / (v_area_list.max() - v_area_list.min())
        ) * 2000  # Scaling Factor

        # Position area graph
        nx.draw_networkx_nodes(
            G,
            pos,
            node_color=node_colors,
            node_size=p_area_list,
            linewidths=node_linewidths,
            edgecolors=node_edgecolors,
            alpha=0.9,
            ax=ax_p,
        )
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_p
        )
        nx.draw_networkx_labels(G, pos, node_labels_p, font_size=9, font_weight="bold", ax=ax_p)
        ax_p.axis("off")
        ax_p.set_title("Position Area")

        # Velocity area graph
        nx.draw_networkx_nodes(
            G,
            pos,
            node_color=node_colors,
            node_size=v_area_list,
            linewidths=node_linewidths,
            edgecolors=node_edgecolors,
            alpha=0.9,
            ax=ax_v,
        )
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_v
        )
        nx.draw_networkx_labels(G, pos, node_labels_v, font_size=7, font_weight="bold", ax=ax_v)
        ax_v.axis("off")
        ax_v.set_title("Velocity Area")

        # Total area graph
        nx.draw_networkx_nodes(
            G,
            pos,
            node_color=node_colors,
            node_size=tot_area_list,
            linewidths=node_linewidths,
            edgecolors=node_edgecolors,
            alpha=0.9,
            ax=ax_tot,
        )
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_tot
        )
        nx.draw_networkx_labels(G, pos, node_labels_tot, font_size=7, font_weight="bold", ax=ax_tot)
        ax_tot.axis("off")
        ax_tot.set_title("Total Area")

        # # Create legend
        # legend_elements = [
        #     mpatches.Patch(facecolor="#FF6B6B", label="Corridor 1"),
        #     mpatches.Patch(facecolor="#4ECDC4", label="Corridor 2"),
        #     mpatches.Patch(facecolor="#FFE66D", label="Corridor 3"),
        #     mpatches.Patch(facecolor="#CCCCCC", label="No Corridor"),
        # ]
        # ax2.legend(handles=legend_elements, loc="best", fontsize=14)

        plt.tight_layout()
        plt.savefig(
            f"../../../data/plots/{folder_name}/{scenario_prefix}component_network_graph_detail_area.png",
            dpi=300,
            bbox_inches="tight",
        )

    if close_figures:
        plt.close("all")

    return pos


def create_reach_graph_from_dataframe_file(dataframe_file):
    """
    Create a directed graph where reach nodes are individual nodes with position and velocity bounds.

    Parameters:
    dataframe_file: path to CSV/parquet file (format: *_ReachGraph.csv or *_ReachGraph.parquet)

    Returns:
    G: NetworkX DiGraph where nodes are reach nodes
    df: DataFrame with reach node information
    reach_node_data: Dictionary with reach node details
    """
    path = Path(dataframe_file)

    # Read dataframe file
    if path.suffix == ".csv":
        df = pd.read_csv(path)
    elif path.suffix == ".parquet":
        df = pd.read_parquet(path)
    else:
        raise Exception("Invalid file type")

    # Clean column names (remove extra spaces)
    df.columns = df.columns.str.strip()

    # Collect column names matching "Corridor_{i}"
    corridor_columns = [col for col in df.columns if re.match(r"^Corridor_\d+$", col)]

    # Parse predecessor and successor columns
    df["Predecessor"] = df["Predecessor"].apply(parse_list_column)
    df["Successor"] = df["Successor"].apply(parse_list_column)

    # Create directed graph with reach nodes as nodes
    G = nx.DiGraph()

    # Collect reach node data
    reach_node_data = {}
    for _, row in df.iterrows():
        node_id = row["ReachNode_id"]

        # Get corridor information
        corridors = []
        corridor_num = 1
        for corridor in corridor_columns:
            if row[corridor] == 1:
                corridors.append(corridor_num)
            corridor_num += 1

        # Extract position and velocity bounds
        p_lon_min = row["p_lon_min"]
        p_lon_max = row["p_lon_max"]
        p_lat_min = row["p_lat_min"]
        p_lat_max = row["p_lat_max"]
        v_lon_min = row["v_lon_min"]
        v_lon_max = row["v_lon_max"]
        v_lat_min = row["v_lat_min"]
        v_lat_max = row["v_lat_max"]

        # Calculate position and velocity areas
        p_area = abs(p_lon_max - p_lon_min) * abs(p_lat_max - p_lat_min)
        v_area = abs(v_lon_max - v_lon_min) * abs(v_lat_max - v_lat_min)
        tot_area = p_area + v_area

        # Get component and timestep
        comp_id = row["ConnComp_id"]
        timestep = row["Timestep"]
        successors = row["Successor"]

        reach_node_data[node_id] = {
            "id": node_id,
            "comp_id": comp_id,
            "corridors": corridors,
            "timestep": timestep,
            "p_area": p_area,
            "v_area": v_area,
            "tot_area": tot_area,
            "p_lon_min": p_lon_min,
            "p_lon_max": p_lon_max,
            "p_lat_min": p_lat_min,
            "p_lat_max": p_lat_max,
            "v_lon_min": v_lon_min,
            "v_lon_max": v_lon_max,
            "v_lat_min": v_lat_min,
            "v_lat_max": v_lat_max,
        }

        # Add node to graph
        G.add_node(node_id, comp_id=comp_id, corridors=corridors, timestep=timestep)

        # Add edges based on successors
        for succ in successors:
            if succ in reach_node_data or succ >= 0:  # Successor node should exist or be valid
                G.add_edge(node_id, succ)

    return G, df, reach_node_data


def visualize_reach_graph(
    G,
    df,
    reach_node_data,
    figsize=(20, 12),
    output_prefix="reach_graph",
    folder_name="",
    scenario_name="",
    plots_root=None,
    close_figures=True,
    agent_component_ids=None,
    agent_border_color="#1f77b4",
):
    """
    Visualize the reach graph with reach nodes as individual nodes.

    Parameters:
    G: NetworkX graph where nodes are reach nodes
    df: DataFrame with reach node information
    reach_node_data: Dictionary with reach node details
    figsize: tuple for figure size
    output_prefix: prefix for output file names (can include scenario name)
    folder_name: name of folder in base directory. If not given, scenario_name will be taken as folder name.
    scenario_name: name of scenario to organize plots in subfolder
    """
    # Create layout based on Timestep if available
    # Create layout based on Timestep if available
    has_timestep = "Timestep" in df.columns

    if folder_name == "":
        folder_name = scenario_name

    if has_timestep:
        # Group nodes by timestep
        timestep_groups = {}
        for node in G.nodes():
            ts = reach_node_data[node]["timestep"]
            if ts not in timestep_groups:
                timestep_groups[ts] = []
            timestep_groups[ts].append(node)

        pos = {}
        for timestep, nodes in timestep_groups.items():
            x = timestep
            num_nodes = len(nodes)
            if num_nodes == 1:
                y_positions = [0]
            else:
                y_positions = np.linspace(-num_nodes / 2, num_nodes / 2, num_nodes)

            for i, node in enumerate(nodes):
                pos[node] = (x, y_positions[i])
    else:
        # Fallback to spring layout
        pos = nx.spring_layout(G, k=3, iterations=50, seed=42)

    # Create node colors based on corridor membership
    node_colors = []
    for node in G.nodes():
        corridors = reach_node_data[node]["corridors"]
        node_colors.append(get_node_color(corridors))

    # Create legend
    legend_elements = [
        mpatches.Patch(facecolor="#FF6B6B", label="Corridor 1"),
        mpatches.Patch(facecolor="#4ECDC4", label="Corridor 2"),
        mpatches.Patch(facecolor="#FFE66D", label="Corridor 3"),
        mpatches.Patch(facecolor="#CCCCCC", label="No Corridor"),
    ]

    # ===== First PLOT: Reach graph overview =====
    fig, ax1 = plt.subplots(1, 1, figsize=figsize)
    ax1.set_title("Reach Graph - Overview", fontsize=14, fontweight="bold")

    nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=2500, alpha=0.9, ax=ax1)
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax1
    )

    expert_component_ids = []
    if "Expert_trajectory" in df.columns and "ConnComp_id" in df.columns:
        expert_component_ids = list(df.loc[df["Expert_trajectory"] == 1, "ConnComp_id"].dropna().unique())
    expert_nodes = [node for node in G.nodes() if reach_node_data[node]["comp_id"] in expert_component_ids]
    _draw_border_overlay(G, pos, expert_nodes, ax1, color="black", node_size=2750, linewidth=3.0, zorder=5)
    if agent_component_ids is not None:
        agent_nodes = [node for node in G.nodes() if reach_node_data[node]["comp_id"] in set(agent_component_ids)]
        _draw_border_overlay(
            G,
            pos,
            agent_nodes,
            ax1,
            color=agent_border_color,
            node_size=2350,
            linewidth=3.0,
            zorder=6,
        )

    # Simple labels for first plot
    simple_labels = {}
    for node in G.nodes():
        corridors = reach_node_data[node]["corridors"]
        corridor_str = ",".join(map(str, corridors)) if corridors else "-"
        simple_labels[node] = f"N{node}\n[{corridor_str}]"

    nx.draw_networkx_labels(G, pos, simple_labels, font_size=10, font_weight="bold", ax=ax1)

    ax1.axis("off")
    ax1.legend(handles=legend_elements, loc="best", fontsize=14)

    plt.tight_layout()
    output_dir = _resolve_plots_root(plots_root) / folder_name
    output_dir.mkdir(parents=True, exist_ok=True)
    plt.savefig(output_dir / f"{output_prefix}_overview.png", dpi=300, bbox_inches="tight")

    # ===== Second PLOT: Reach graph with total area =====
    precision = 3
    node_labels_tot = {}
    tot_area_list = []
    for node in G.nodes():
        tot_area = reach_node_data[node]["tot_area"]
        tot_area_list.append(tot_area)
        node_labels_tot[node] = f"N{node}\n{tot_area:.{precision}f}"

    # Normalize
    tot_area_list = np.array(tot_area_list)
    if tot_area_list.max() > tot_area_list.min():
        tot_area_list = ((tot_area_list - tot_area_list.min()) / (tot_area_list.max() - tot_area_list.min())) * 3000
    else:
        tot_area_list = np.ones_like(tot_area_list) * 1500

    fig, ax_total = plt.subplots(1, 1, figsize=figsize)

    nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=tot_area_list, alpha=0.9, ax=ax_total)
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_total
    )
    nx.draw_networkx_labels(G, pos, node_labels_tot, font_size=10, font_weight="bold", ax=ax_total)
    ax_total.axis("off")
    ax_total.set_title("Reach Graph - With Total Area (p+v)", fontsize=15, fontweight="bold")
    ax_total.legend(handles=legend_elements, loc="best", fontsize=14)

    plt.tight_layout()
    plt.savefig(output_dir / f"{output_prefix}_area.png", dpi=300, bbox_inches="tight")

    if close_figures:
        plt.close("all")

    # ===== Third PLOT: Reach graph with position and velocity areas =====
    # fig = plt.figure(figsize=figsize)
    # gs = fig.add_gridspec(1, 2)
    # ax_p = fig.add_subplot(gs[0, 0])
    # ax_v = fig.add_subplot(gs[0, 1])
    #
    # fig.suptitle("Reach Graph - Position and Velocity Areas", fontsize=14, fontweight="bold")
    #
    # # Extract area information
    # node_labels_p = {}
    # node_labels_v = {}
    # p_area_list = []
    # v_area_list = []
    # for node in G.nodes():
    #     p_area = reach_node_data[node]["p_area"]
    #     p_area_list.append(p_area)
    #     v_area = reach_node_data[node]["v_area"]
    #     v_area_list.append(v_area)
    #     node_labels_p[node] = f"N{node}\n{p_area:.{precision}f}"
    #     node_labels_v[node] = f"N{node}\n{v_area:.{precision}f}"
    #
    # # Normalize lists
    # p_area_list = np.array(p_area_list)
    # v_area_list = np.array(v_area_list)
    #
    # if p_area_list.max() > p_area_list.min():
    #     p_area_list = (
    #         (p_area_list - p_area_list.min()) / (p_area_list.max() - p_area_list.min())
    #     ) * 2000
    # else:
    #     p_area_list = np.ones_like(p_area_list) * 1000
    #
    # if v_area_list.max() > v_area_list.min():
    #     v_area_list = (
    #         (v_area_list - v_area_list.min()) / (v_area_list.max() - v_area_list.min())
    #     ) * 2000
    # else:
    #     v_area_list = np.ones_like(v_area_list) * 1000
    #
    # # Position area graph
    # nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=p_area_list, alpha=0.9, ax=ax_p)
    # nx.draw_networkx_edges(
    #     G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_p
    # )
    # nx.draw_networkx_labels(G, pos, node_labels_p, font_size=8, font_weight="bold", ax=ax_p)
    # ax_p.axis("off")
    # ax_p.set_title("Position Area")
    #
    # # Velocity area graph
    # nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=v_area_list, alpha=0.9, ax=ax_v)
    # nx.draw_networkx_edges(
    #     G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_v
    # )
    # nx.draw_networkx_labels(G, pos, node_labels_v, font_size=8, font_weight="bold", ax=ax_v)
    # ax_v.axis("off")
    # ax_v.set_title("Velocity Area")
    #
    # plt.tight_layout()
    # plt.savefig(f"../../../data/plots/{scenario_name}/{output_prefix}_pv_areas.png", dpi=300, bbox_inches="tight")

    return pos


def print_reach_graph_stats(G, df, reach_node_data):
    """Print basic statistics about the reach graph"""
    print("\n========== Reach Graph Statistics ==========")
    print(f"Number of reach nodes: {G.number_of_nodes()}")
    print(f"Number of edges between reach nodes: {G.number_of_edges()}")
    print(f"Is directed: {G.is_directed()}")
    print(f"Is connected: {nx.is_weakly_connected(G)}")

    if nx.is_directed_acyclic_graph(G):
        print("Graph is a DAG (Directed Acyclic Graph)")
    else:
        print("Graph contains cycles")

    print("\n--- Reach Node Summary ---")
    print(
        f"{'Node ID':<10} {'Component':<12} {'Corridors':<15} {'Timestep':<10} {'Total Area':<15} {'P Area':<12} {'V Area':<12}"
    )
    print("-" * 100)

    for node in sorted(G.nodes()):
        node_info = reach_node_data[node]
        comp_id = node_info["comp_id"]
        corridors = node_info["corridors"]
        timestep = node_info["timestep"]
        tot_area = node_info["tot_area"]
        p_area = node_info["p_area"]
        v_area = node_info["v_area"]

        corridor_str = str(corridors)
        timestep_str = str(timestep) if timestep is not None else "N/A"
        tot_area_str = f"{tot_area:.6f}"
        p_area_str = f"{p_area:.6f}"
        v_area_str = f"{v_area:.6f}"

        print(
            f"{node:<10} {comp_id:<12} {corridor_str:<15} {timestep_str:<10} {tot_area_str:<15} {p_area_str:<12} {v_area_str:<12}"
        )


def print_graph_stats(G, df, component_data):
    """Print basic statistics about the component graph"""
    print(f"Number of components: {G.number_of_nodes()}")
    print(f"Number of edges between components: {G.number_of_edges()}")
    print(f"Total number of nodes across all components: {len(df)}")
    print(f"Is directed: {G.is_directed()}")
    print(f"Is connected: {nx.is_weakly_connected(G)}")

    if nx.is_directed_acyclic_graph(G):
        print("Graph is a DAG (Directed Acyclic Graph)")
    else:
        print("Graph contains cycles")

    print("\n--- Component Summary ---")
    print(
        f"{'Component':<12} {'Nodes':<30} {'Corridors':<15} {'Timestep':<10} {'Area':<12} {'p area':<12} {'v area':<12}"
    )
    print("-" * 110)

    for comp in G.nodes():
        nodes = component_data[comp]["nodes"].to_list()[0]
        corridors = component_data[comp]["corridors"]
        timestep = component_data[comp]["timestep"]
        tot_area = component_data[comp]["tot_area"]
        p_area = component_data[comp]["p_area"]
        v_area = component_data[comp]["v_area"]

        nodes_str = str(nodes)[:25] + "..." if len(str(nodes)) > 25 else str(nodes)
        corridor_str = str(corridors)
        timestep_str = str(timestep) if timestep is not None else "N/A"
        tot_area_str = f"{tot_area:.5f}"
        p_area_str = f"{p_area:.5f}"
        v_area_str = f"{v_area:.5f}"

        print(
            f"{comp:<12} {nodes_str:<30} {corridor_str:<15} {timestep_str:<10} {tot_area_str:<12} {p_area_str:<12} {v_area_str:<12}"
        )


def visualize_scenario(base_path, scenario_name, plots_root=None, show=False, agent_component_ids=None):
    """
    Visualize ComponentGraph and ReachGraph for a given scenario.

    Parameters:
    scenario_name: Name of the scenario (e.g., "DEU_LocationBLower1-1_110351_T-10500")
    """
    base_path = Path(base_path)
    # Determine which file type the directory contains
    if any(base_path.glob("*.csv")):
        extension = ".csv"
    else:
        extension = ".parquet"
    comp_file = base_path / f"{scenario_name}_ConnCompGraph{extension}"
    reach_file = base_path / f"{scenario_name}_ReachGraph{extension}"

    # create directory for plots for this scenario if it doesn't exist
    scenario_plots_path = _resolve_plots_root(plots_root) / scenario_name
    scenario_plots_path.mkdir(parents=True, exist_ok=True)

    # ===== EXAMPLE 1: Visualize ComponentGraph =====
    print("=" * 60)
    print("VISUALIZING COMPONENT GRAPH")
    print("=" * 60)

    # Create graph
    G_comp, df_comp, component_data = create_component_graph_from_dataframe_file(comp_file)

    # Print statistics
    print_graph_stats(G_comp, df_comp, component_data)

    # Visualize (with scenario name in filenames)
    visualize_component_graph(
        G_comp,
        df_comp,
        component_data,
        scenario_name=scenario_name,
        folder_name=scenario_name,
        plots_root=plots_root,
        close_figures=not show,
        agent_component_ids=agent_component_ids,
    )

    # ===== EXAMPLE 2: Visualize ReachGraph =====
    print("\n" + "=" * 60)
    print("VISUALIZING REACH GRAPH")
    print("=" * 60)

    if reach_file.is_file():
        # Create reach graph
        G_reach, df_reach, reach_node_data = create_reach_graph_from_dataframe_file(reach_file)

        # Print statistics
        print_reach_graph_stats(G_reach, df_reach, reach_node_data)

        # Visualize (with scenario name in prefix)
        visualize_reach_graph(
            G_reach,
            df_reach,
            reach_node_data,
            output_prefix=f"{scenario_name}_reach_network_graph",
            scenario_name=scenario_name,
            folder_name=scenario_name,
            plots_root=plots_root,
            close_figures=not show,
            agent_component_ids=agent_component_ids,
        )

    if show:
        plt.show()
        plt.close("all")


def compare_versions_of_comp_graph(path_one, path_two):
    # list all files in path_one
    files_one = set(os.listdir(path_one))

    # split the filenames into prefix_ConnCompGraph.csv/.parquet and prefix_ReachGraph.csv/.parquet
    extension = ".csv" if any(f.endswith(".csv") for f in files_one) else ".parquet"

    comp_files_one = {
        f.split(f"_ConnCompGraph{extension}")[0]: f for f in files_one if f.endswith(f"_ConnCompGraph{extension}")
    }

    reach_files_one = {
        f.split(f"_ReachGraph{extension}")[0]: f for f in files_one if f.endswith(f"_ReachGraph{extension}")
    }

    # for 10 random comp files visualize the component graph for both versions and reach graph for version one
    import random

    # Get 10 random comp file prefixes
    prefixes = list(comp_files_one.keys())
    num_samples = min(10, len(prefixes))
    random_prefixes = random.sample(prefixes, num_samples)

    print(f"Visualizing {num_samples} random component graphs from {path_one}")

    # Visualize each random comp file
    compared_count = 0
    for prefix in random_prefixes:
        # Read both files and compare them
        try:
            comp_file_one = os.path.join(path_one, comp_files_one[prefix])
            comp_file_two = os.path.join(path_two, comp_files_one[prefix])

            # Check if file exists in path_two
            if not os.path.exists(comp_file_two):
                print(f"\nSkipping {prefix}: File not found in path_two")
                continue

            # Read both dataframe files
            if comp_file_one.endswith(".csv"):
                df_one = pd.read_csv(comp_file_one)
            elif comp_file_one.endswith(".parquet"):
                df_one = pd.read_parquet(comp_file_one)
            else:
                raise Exception("Invalid file type")

            if comp_file_two.endswith(".csv"):
                df_two = pd.read_csv(comp_file_two)
            elif comp_file_two.endswith(".parquet"):
                df_two = pd.read_parquet(comp_file_two)
            else:
                raise Exception("Invalid file type")

            # Compare dataframes
            if df_one.equals(df_two):
                print(f"\nSkipping {prefix}: GraphComp files are identical")
                continue

            # Files are different, proceed with visualization
            print(f"\nVisualizing: {prefix} (graphs are DIFFERENT)")
            compared_count += 1

        except Exception as e:
            print(f"Error comparing {prefix}: {str(e)}")
            continue

        # Create directory for plots if it doesn't exist
        plots_path = "../../../data/plots"
        scenario_plots_path = os.path.join(plots_path, prefix)
        if not os.path.exists(scenario_plots_path):
            os.makedirs(scenario_plots_path)

        # Create and visualize component graphs
        try:
            # path one
            comp_file = os.path.join(path_one, comp_files_one[prefix])
            G_comp, df_comp, component_data = create_component_graph_from_dataframe_file(comp_file)
            print_graph_stats(G_comp, df_comp, component_data)
            visualize_component_graph(
                G_comp, df_comp, component_data, folder_name=prefix, scenario_name=f"{prefix}_fixed"
            )

            # path two
            comp_file = os.path.join(path_two, comp_files_one[prefix])
            G_comp, df_comp, component_data = create_component_graph_from_dataframe_file(comp_file)
            print_graph_stats(G_comp, df_comp, component_data)
            visualize_component_graph(
                G_comp, df_comp, component_data, folder_name=prefix, scenario_name=f"{prefix}_bug"
            )
        except Exception as e:
            print(f"Error visualizing {prefix}: {str(e)}")

        # visualize reach graph
        reach_file = os.path.join(path_one, reach_files_one[prefix])
        G_reach, df_reach, reach_data = create_reach_graph_from_dataframe_file(reach_file)
        print_reach_graph_stats(G_reach, df_reach, reach_data)
        visualize_reach_graph(G_reach, df_reach, reach_data, scenario_name=prefix)

    print(f"\n\nTotal graphs compared (with differences): {compared_count}")


# Example usage
if __name__ == "__main__":
    # How to create visulatizion for one specific scenario
    # Specify the scenario name
    base_path = "../../../data/trajectories/dataframes/exiD_from_server_test"
    scenario_name = "DEU_AachenBrand-1_4522050_T-22199_ego10524"

    # Visualize the scenario
    visualize_scenario(base_path, scenario_name)

    # How to create visualization for 10 random scenarios at once
    # compare_versions_of_comp_graph(
    #     "../../../data/trajectories/dataframes/csv_area", "../../../data/trajectories/dataframes/csv_traj"
    # )
