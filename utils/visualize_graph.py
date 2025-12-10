"""
Used for visualization of ComponentGraph from csv files
    NB: Initially written by AI, before modifications
Created on 17.10.25
by: jokkus
"""

import ast
import re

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


def create_component_graph_from_csv(csv_file):
    """
    Create a directed graph where components are nodes and contain lists of nodes.
    This is based on the Reachnode Graph, not the connected components graph
    NB currently only works with exactly 3 corridors

    Parameters:
    csv_file: path to CSV file or CSV string
    """
    # Read CSV
    df = pd.read_csv(csv_file)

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

        component_data[component] = {
            "nodes": nodes_in_comp,
            "corridors": corridors,
            "timestep": timestep,
            "p_area": p_area,
            "v_area": v_area,
            "tot_area": tot_area,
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
    }

    if len(corridors) == 0:
        return "#CCCCCC"  # Gray
    elif len(corridors) == 1:
        return corridor_colors[corridors[0]]
    else:
        # Blend colors for multiple corridors
        blended = np.mean([corridor_colors[c] for c in corridors], axis=0)
        return blended


def visualize_component_graph(G, df, component_data, figsize=(20, 12)):
    """
    Visualize the component graph with node labels.

    Parameters:
    G: NetworkX graph where nodes are components
    df: DataFrame with node information
    component_data: Dictionary with component details
    figsize: tuple for figure size
    """
    you_want_more_plots = False  # Bool if additional more detailed plots should be created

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
    for comp in G.nodes():
        corridors = component_data[comp]["corridors"]
        node_colors.append(get_node_color(corridors))

    # Create figure with two subplots
    fig, ax1 = plt.subplots(1, 1, figsize=figsize)

    # ===== Plotting ====
    # ===== First PLOT: Component graph with simple labels =====
    ax1.set_title("Component Graph - Overview", fontsize=14, fontweight="bold")

    nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=2500, alpha=0.9, ax=ax1)
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax1
    )

    # Simple labels for first plot
    simple_labels = {}
    for comp in G.nodes():
        corridors = component_data[comp]["corridors"]
        corridor_str = ",".join(map(str, corridors)) if corridors else "-"
        simple_labels[comp] = f"C{comp}\n[{corridor_str}]"

    nx.draw_networkx_labels(G, pos, simple_labels, font_size=15, font_weight="bold", ax=ax1)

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
    plt.savefig("../data/plots/component_network_graph.png", dpi=300, bbox_inches="tight")

    # ===== Second PLOT: Component graph with total area =====
    precision = 3  # floating point number precision
    node_labels_tot = {}
    tot_area_list = []
    for comp in G.nodes():
        tot_area = component_data[comp]["tot_area"]
        tot_area_list.append(tot_area)
        node_labels_tot[comp] = f"C{comp}\n{tot_area:.{precision}f}"

    # normalize
    tot_area_list = np.array(tot_area_list)
    tot_area_list = (
        (tot_area_list - tot_area_list.min()) / (tot_area_list.max() - tot_area_list.min())
    ) * 5000  # Scaling Factor

    fig, ax_total = plt.subplots(1, 1, figsize=figsize)

    # Total area graph
    nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=tot_area_list, alpha=0.9, ax=ax_total)
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_total
    )
    nx.draw_networkx_labels(G, pos, node_labels_tot, font_size=15, font_weight="bold", ax=ax_total)
    ax_total.axis("off")
    ax_total.set_title("Component Graph - With area (p+v)", fontsize=15, fontweight="bold")
    ax_total.legend(handles=legend_elements, loc="best", fontsize=14)

    plt.tight_layout()
    plt.savefig("../data/plots/component_network_graph_area.png", dpi=300, bbox_inches="tight")

    if you_want_more_plots:
        # ===== PLOT: Detailed view with reach node information =====
        # Extract label relevant information
        node_labels = {}
        for comp in G.nodes():
            nodes = component_data[comp]["nodes"]
            # Create label with component and its nodes
            corridor_str = ",".join(map(str, corridors)) if corridors else "-"
            nodes_str = ", ".join(map(str, sorted(nodes)))
            node_labels[comp] = f"C{comp}\nCorr: [{corridor_str}]\n{nodes_str}"

        fig, ax2 = plt.subplots(1, 1, figsize=figsize)
        ax2.set_title("Component Graph - Detailed (with Node ids)", fontsize=14, fontweight="bold")

        nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=2500, alpha=0.9, ax=ax2)
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax2
        )
        nx.draw_networkx_labels(G, pos, node_labels, font_size=9, font_weight="bold", ax=ax2)

        ax2.axis("off")

        # Add legend
        ax2.legend(handles=legend_elements, loc="best", fontsize=14)

        plt.tight_layout()
        plt.savefig("../data/plots/component_network_graph_detail_nodes.png", dpi=300, bbox_inches="tight")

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
        nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=p_area_list, alpha=0.9, ax=ax_p)
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_p
        )
        nx.draw_networkx_labels(G, pos, node_labels_p, font_size=9, font_weight="bold", ax=ax_p)
        ax_p.axis("off")
        ax_p.set_title("Position Area")

        # Velocity area graph
        nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=v_area_list, alpha=0.9, ax=ax_v)
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax_v
        )
        nx.draw_networkx_labels(G, pos, node_labels_v, font_size=7, font_weight="bold", ax=ax_v)
        ax_v.axis("off")
        ax_v.set_title("Velocity Area")

        # Total area graph
        nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=tot_area_list, alpha=0.9, ax=ax_tot)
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
        plt.savefig("../data/plots/component_network_graph_detail_area.png", dpi=300, bbox_inches="tight")

    return pos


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


# Example usage
if __name__ == "__main__":
    # Replace 'your_file.csv' with your actual CSV file path
    csv_file = "../data/trajectories/dataframes/csv/DEU_LocationAUpper28-1_287351_T-7500_ConnCompGraph.csv"

    # Create graph
    G, df, component_data = create_component_graph_from_csv(csv_file)

    # Print statistics
    print_graph_stats(G, df, component_data)

    # Visualize
    visualize_component_graph(G, df, component_data)
    plt.show()
