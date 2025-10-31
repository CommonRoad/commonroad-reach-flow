import time

import cr_reach_flow.cr_reach_flow_core as core
import matplotlib.pyplot as plt
import networkx as nx
from cr_reach_flow.types import ReachGraph

from utils import config


class CostVisualizer:
    """
    This class is planned to create the framework for visualization when called on each calculation of cost
        Currently an "order of computation"(computationGraph), and "cost per edge graphs"(costGraph) are provided
    """

    computationGraph: nx.Graph
    costGraph: nx.Graph

    def __init__(self):
        self.computationGraph = nx.MultiDiGraph()
        self.costGraph = nx.MultiDiGraph()

        self.computationFig = plt.figure()
        self.costFig = plt.figure()

        self.computationax = self.computationFig.add_subplot(111)
        self.costax = self.costFig.add_subplot(111)

        self.prev_node = "0"  # Commonroad starts counting at timestep 1, but networkx reuquires "0"
        self.prev_step = 0
        self.list_nodes = [self.prev_node]  # init with first node
        self.dict_nodes = {}
        self.current_time = time.strftime("%Y.%m.%d:%H:%M:%S", time.localtime())

        self.computationGraph.add_node(self.prev_node)  # might be unnecessary
        self.costGraph.add_node(self.prev_node)  # might be unnecessary

        self.computationPos = None  # layout determinator (empty initialization)
        self.costPos = None  # layout determinator (empty initialization)

        self.count_calculations = 0  # Used to show the order of calculation

        self.count_graphs = 0

    def __del__(self):
        """
        Method to handle the killing of an object
            251014: Call save_graph()
            251024: Commented out save_graph()
        :return:
        """
        # self.save_graph(show_graph=True)
        # print("=====" * 5, "TERMINATE", "=====" * 5)

    def save_graph(self, save_path=config.ConnCompGraph_SavePath, show_graph=True):
        """
        Draws nodes, edges, and labels belonging to self.computationGraph and self.costGraph
        :param save_path: (String): path to where the drawn graph will be saved
        :param show_graph: (bool): Selector if a matplotlib graph should be created/shown
        :return:
        """
        save_path_computation = (
            save_path + self.current_time + "_" + "computationGraph" + str(self.count_graphs) + ".png"
        )
        save_path_cost = save_path + self.current_time + "_" + "costGraph" + "_" + str(self.count_graphs) + ".png"
        self.count_graphs += 1

        self.computationPos = nx.bfs_layout(self.computationGraph, "0")  # layout determinator
        self.costPos = nx.bfs_layout(self.costGraph, "0")  # layout determinator
        nx.draw_networkx_nodes(
            self.computationGraph, self.computationPos, self.list_nodes, node_color="teal", ax=self.computationax
        )
        nx.draw_networkx_nodes(self.costGraph, self.costPos, self.list_nodes, node_color="teal", ax=self.costax)

        # 3. Add labels to the nodes (251014: "timestep _ order of computation at timestep")
        labels = {}
        for node_name in self.list_nodes:
            labels[str(node_name)] = str(node_name)
        nx.draw_networkx_labels(self.computationGraph, self.computationPos, labels, font_size=7, ax=self.computationax)

        self.add_edges()
        self.add_node_label_calc_step()

        self.computationFig.suptitle(config.ConnCompGraph_computationGraphTitle)
        self.costFig.suptitle(config.ConnCompGraph_costGraphTitle)

        self.computationFig.tight_layout()
        self.costFig.tight_layout()

        self.computationFig.savefig(save_path_computation)
        self.costFig.savefig(save_path_cost)
        if show_graph:
            self.computationFig.show()
            self.costFig.show()

    def add_node(self, step, cost):
        """
        Method to attach nodes to the nx.graph handled by the class
        Assumes that a node with a timestep difference of 1 to the last node is a child node
            TODO verify or update to contain the true parrent/child nodes

        Currently being called each time cost is calculated
        :param integer step: Indicator showing which step of the calculation the current node belongs to
        :param float cost: The cost calculated for the current node
        :return: None
        """
        if str(step) not in self.dict_nodes.keys():
            self.dict_nodes[f"{step}"] = []

        node_id = f"{step}_{len(self.dict_nodes[f'{step}'])}"

        if step != self.prev_step + 1 and self.prev_step != 0:
            try:
                self.prev_node = self.dict_nodes[f"{step - 1}"][-1]
            except KeyError:  # assuming this is due to init (otherwise prev timesteps should always exist)
                self.prev_node = "0"
            pass

        elif step != self.prev_step + 1 and self.prev_step == 0:  # initial condition
            # self.prev_node = "0"  # OBS: might break here
            pass
        else:
            pass

        self.computationGraph.add_node(node_id, calc_step=self.count_calculations)
        self.costGraph.add_node(node_id, calc_step=self.count_calculations)
        self.computationGraph.add_edge(self.prev_node, node_id, weight=cost)
        self.costGraph.add_edge(self.prev_node, node_id, weight=cost)
        self.dict_nodes[f"{step}"].append(node_id)
        self.list_nodes.append(node_id)

        self.prev_node = node_id
        self.prev_step = step
        self.count_calculations += 1

    def add_edges(self):
        """
        Viasualizes edge weights on the graph. By adding weight as edge label and changing the edge thickness.
        Code addapted from: https://qxf2.com/blog/drawing-weighted-graphs-with-networkx/
        :return: None
        """
        all_weights = []
        # 4 a. Iterate through the graph nodes to gather all the weights
        for node1, node2, data in self.costGraph.edges(data=True):
            all_weights.append(data["weight"])  # we'll use this when determining edge thickness

        # 4 b. Get unique weights
        unique_weights = list(set(all_weights))

        # 4 c. Plot the edges - one by one!
        for weight in unique_weights:
            # 4 d. Form a filtered list with just the weight you want to draw
            weighted_edges = [
                (node1, node2)
                for (node1, node2, edge_attr) in self.costGraph.edges(data=True)
                if edge_attr["weight"] == weight
            ]
            # 4 e. Multiplying by [num_nodes/sum(all_weights)]to scale the edge widths for cost graph
            width = weight * len(self.list_nodes) * 3.0 / sum(all_weights)
            nx.draw_networkx_edges(self.costGraph, self.costPos, edgelist=weighted_edges, width=width, ax=self.costax)

            nx.draw_networkx_edges(
                self.computationGraph, self.computationPos, edgelist=weighted_edges, width=1, ax=self.computationax
            )  # equal width for all edges

        # Formatting edge labels
        labels = nx.get_edge_attributes(self.costGraph, "weight")
        for lab in labels:
            labels[lab] = "{:.2f}".format(labels[lab])
        # nx.draw_networkx_edge_labels(self.costGraph, self.costPos, edge_labels=labels, ax=self.costax)
        # Purposefully not done for computation graph

    def add_node_label_calc_step(self):
        node_label_pos = {n: (x + 0.0, y + 0.03) for n, (x, y) in self.computationPos.items()}
        node_labels = nx.get_node_attributes(self.computationGraph, "calc_step")
        nx.draw_networkx_labels(
            self.computationGraph,
            node_label_pos,
            labels=node_labels,
            font_size=8,
            font_color="orange",
            ax=self.computationax,
        )

    def graph_info(self):
        """
        Method to print useful information in the terminal
        :return: None
        """
        print("=====" * 5, "Graph infomation", "=====" * 5)
        print(f"\tNodes: {self.computationGraph.nodes}")
        print(f"\tEdges: {self.computationGraph.edges}")
        print(f"\tLabels: {nx.get_edge_attributes(self.computationGraph, 'weight')}")


class GraphVisualizer:
    """
    This class handles the visualization of entire graphs.
        The created CR graphs are sent to this class for preprocessing and visualization
        NB: unfinished!!
    """

    def __init__(self):
        self.counter = 0

    def draw_driving_corridors(self, cr_graph: core.graphs.DynamicReachGraph):
        graph = self._reachability_graph_to_networkx(cr_graph)
        print("\t", dir(graph))
        print("\n====Graph info====\n")
        print("\t", graph.nodes.keys())

        # for node in graph.nodes:
        #     print(node)
        pos = nx.bfs_layout(graph, graph.nodes.keys())
        nx.draw(graph, pos)
        plt.show()

    @staticmethod
    def _reachability_graph_to_networkx(reach_graph: ReachGraph) -> nx.Graph:
        """
        Convert the reachability graph to a networkx graph.
            JVH: copied from src.cr_reach_flow.visualization.interactive
        :param reach_graph: The reachability graph.
        :return: A networkx representation of the reachability graph.
        """
        graph = nx.DiGraph()

        # add nodes
        for step in range(reach_graph.initial_step, reach_graph.final_step + 1):
            vertices = reach_graph.get_vertices_at_step(step)

            graph.add_nodes_from((reach_graph[v] for v in vertices), layer=step)
            graph.add_edges_from(
                (reach_graph[src], reach_graph[dst]) for src in vertices for dst in reach_graph.get_successors(src)
            )
        return graph


if __name__ == "__main__":
    # Create object
    vis = CostVisualizer()

    # Add nodes
    vis.add_node(11, 5.0)
    vis.add_node(11, 5)
    vis.add_node(12, 5)
    vis.add_node(13, 1.66)
    vis.add_node(11, 2.5)
    vis.add_node(13, 1.66)

    # Supplemental
    vis.graph_info()
    # print(vis.dict_nodes)
    # print(vis.dict_nodes.keys())
    # print(vis.list_nodes)

    #
    vis.save_graph()
