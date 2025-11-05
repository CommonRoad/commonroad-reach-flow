"""
Used for visualization of ComponentGraph from csv files
    NB: Written mostly by AI
Created on 17.10.25
by: jokkus
"""

import ast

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

    Parameters:
    csv_file: path to CSV file or CSV string
    """
    # Read CSV
    df = pd.read_csv(csv_file)

    # Clean column names (remove extra spaces)
    df.columns = df.columns.str.strip()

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
        nodes_in_comp = comp_df["ReachNode_id"].tolist()

        # Get corridor information (assuming all nodes in component share corridors)
        first_row = comp_df.iloc[0]
        corridors = []
        if first_row["Corridor_0"] == 1:
            corridors.append(1)
        if first_row["Corridor_1"] == 1:
            corridors.append(2)
        if first_row["Corridor_2"] == 1:
            corridors.append(3)

        # Get timestep if available
        timestep = None
        if "Timestep" in df.columns:
            timestep = first_row["Timestep"]
        elif "timestep" in df.columns:
            timestep = first_row["timestep"]

        component_data[component] = {"nodes": nodes_in_comp, "corridors": corridors, "timestep": timestep}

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
        1: np.array([1.0, 0.42, 0.42]),  # Red for corridor 1
        2: np.array([0.31, 0.80, 0.77]),  # Teal for corridor 2
        3: np.array([1.0, 0.90, 0.43]),  # Yellow for corridor 3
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
    # Create layout based on Timestep if available
    has_timestep = "Timestep" in df.columns or "timestep" in df.columns

    if has_timestep:
        timestep_col = "Timestep" if "Timestep" in df.columns else "timestep"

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
    node_labels = {}

    for comp in G.nodes():
        corridors = component_data[comp]["corridors"]
        nodes = component_data[comp]["nodes"]

        node_colors.append(get_node_color(corridors))

        # Create label with component and its nodes
        corridor_str = ",".join(map(str, corridors)) if corridors else "-"
        nodes_str = ", ".join(map(str, sorted(nodes)))
        node_labels[comp] = f"Comp {comp}\nCorr: [{corridor_str}]\nNodes: {nodes_str}"

    # Create figure with two subplots
    fig, ax1 = plt.subplots(1, 1, figsize=figsize)

    # ===== Plotting ====
    you_want_more_plots = False  # Bool if additional plots should be created

    # ===== LEFT PLOT: Component graph with simple labels =====
    ax1.set_title("Component Graph - Overview", fontsize=14, fontweight="bold")

    nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=1500, alpha=0.9, ax=ax1)
    nx.draw_networkx_edges(
        G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax1
    )

    # Simple labels for left plot
    simple_labels = {}
    for comp in G.nodes():
        corridors = component_data[comp]["corridors"]
        corridor_str = ",".join(map(str, corridors)) if corridors else "-"
        simple_labels[comp] = f"C{comp}\n[{corridor_str}]"

    nx.draw_networkx_labels(G, pos, simple_labels, font_size=10, font_weight="bold", ax=ax1)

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

    if you_want_more_plots:
        fig, ax2 = plt.subplots(1, 1, figsize=figsize)
        # ===== RIGHT PLOT: Detailed view with all node information =====
        ax2.set_title("Component Graph - Detailed (with Nodes)", fontsize=14, fontweight="bold")

        nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=2500, alpha=0.9, ax=ax2)
        nx.draw_networkx_edges(
            G, pos, edge_color="gray", arrows=True, arrowsize=20, arrowstyle="->", alpha=0.5, width=2, ax=ax2
        )
        nx.draw_networkx_labels(G, pos, node_labels, font_size=7, font_weight="bold", ax=ax2)

        ax2.axis("off")

        # Create legend
        legend_elements = [
            mpatches.Patch(facecolor="#FF6B6B", label="Corridor 1"),
            mpatches.Patch(facecolor="#4ECDC4", label="Corridor 2"),
            mpatches.Patch(facecolor="#FFE66D", label="Corridor 3"),
            mpatches.Patch(facecolor="#CCCCCC", label="No Corridor"),
        ]
        fig.legend(handles=legend_elements, loc="lower center", fontsize=11, ncol=4, bbox_to_anchor=(0.5, -0.02))

        plt.tight_layout()

        # ===== 2nd PLOT: Component-level graph =====
        # NB this unneccessarily recreates the graph, otherwise it's the same as the 1st plot
        fig3, ax_comp = plt.subplots(1, 1, figsize=figsize)
        ax_comp.set_title("Component-Level Graph", fontsize=14, fontweight="bold")
        # Create component graph
        G_comp = nx.DiGraph()
        component_corridors = {}

        # Add component nodes
        for component in df["ConnComp_id"].unique():
            comp_data = df[df["ConnComp_id"] == component].iloc[0]
            corridors = []
            if comp_data["Corridor_0"] == 1:
                corridors.append(1)
            if comp_data["Corridor_1"] == 1:
                corridors.append(2)
            if comp_data["Corridor_2"] == 1:
                corridors.append(3)
            component_corridors[component] = corridors
            G_comp.add_node(component)

        # Add edges between components based on node connections
        for _, row in df.iterrows():
            current_component = row["ConnComp_id"]
            # current_node = row["ReachNode_id"]

            # Check successors
            for succ in row["Successor"]:
                succ_component = df[df["ConnComp_id"] == succ]["ConnComp_id"].values
                if len(succ_component) > 0 and succ_component[0] != current_component:
                    G_comp.add_edge(current_component, succ_component[0])

        # Position components based on timestep if available
        if "Timestep" in df.columns or "timestep" in df.columns:
            timestep_col = "Timestep" if "Timestep" in df.columns else "timestep"
            comp_timesteps = df.groupby("ConnComp_id")[timestep_col].first().to_dict()
            comp_timestep_groups = {}
            for comp, ts in comp_timesteps.items():
                if ts not in comp_timestep_groups:
                    comp_timestep_groups[ts] = []
                comp_timestep_groups[ts].append(comp)

            pos_comp = {}
            for timestep, comps in comp_timestep_groups.items():
                x = timestep
                num_comps = len(comps)
                if num_comps == 1:
                    y_positions = [0]
                else:
                    y_positions = np.linspace(-num_comps / 2, num_comps / 2, num_comps)
                for i, comp in enumerate(comps):
                    pos_comp[comp] = (x, y_positions[i])
        else:
            pos_comp = nx.spring_layout(G_comp, k=2, iterations=50, seed=42)

        # Color components
        comp_colors = [get_node_color(component_corridors[comp]) for comp in G_comp.nodes()]

        # Draw component graph
        nx.draw_networkx_nodes(G_comp, pos_comp, node_color=comp_colors, node_size=1000, alpha=0.9, ax=ax_comp)
        nx.draw_networkx_edges(
            G_comp,
            pos_comp,
            edge_color="gray",
            arrows=True,
            arrowsize=20,
            arrowstyle="->",
            alpha=0.5,
            width=2,
            ax=ax_comp,
        )

        # Create component labels with corridor info
        comp_labels = {}
        for comp in G_comp.nodes():
            corridors = component_corridors[comp]
            corridor_str = ",".join(map(str, corridors)) if corridors else "-"
            comp_labels[comp] = f"C:{comp}\n[{corridor_str}]"

        nx.draw_networkx_labels(G_comp, pos_comp, comp_labels, font_size=9, font_weight="bold", ax=ax_comp)

        ax_comp.axis("off")

        plt.tight_layout()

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
    print(f"{'Component':<12} {'Nodes':<30} {'Corridors':<15} {'Timestep':<10}")
    print("-" * 70)

    for comp in sorted(G.nodes()):
        nodes = component_data[comp]["nodes"]
        corridors = component_data[comp]["corridors"]
        timestep = component_data[comp]["timestep"]

        nodes_str = str(nodes)[:25] + "..." if len(str(nodes)) > 25 else str(nodes)
        corridor_str = str(corridors)
        timestep_str = str(timestep) if timestep is not None else "N/A"

        print(f"{comp:<12} {nodes_str:<30} {corridor_str:<15} {timestep_str:<10}")


# Example usage
if __name__ == "__main__":
    # Replace 'your_file.csv' with your actual CSV file path
    csv_file = "data/trajectories/dataframes/csv/2025.11.05:14:40:36_ConnCompGraph.csv"

    # Create graph
    G, df, component_data = create_component_graph_from_csv(csv_file)

    # Print statistics
    print_graph_stats(G, df, component_data)

    # Visualize
    visualize_component_graph(G, df, component_data)
    plt.savefig("component_network_graph.png", dpi=300, bbox_inches="tight")
    plt.show()
