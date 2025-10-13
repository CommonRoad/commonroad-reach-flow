import time

import matplotlib.pyplot as plt
import networkx as nx

from utils import config


class visualizer:
    graph: nx.Graph

    def __init__(self):
        self.graph = nx.MultiDiGraph()

        self.prev_node = "0"
        self.prev_step = 0
        self.list_nodes = [self.prev_node]  # init with first node
        self.dict_nodes = {}
        self.num_created = 0  # To numerate all graphs generated each run
        self.current_time = time.strftime("%Y.%m.%d:%H:%M:%S", time.localtime())

        self.graph.add_node(self.prev_node)  # might be unecessary
        self.pos = nx.bfs_layout(self.graph, "0")  # layout determinator

        self.count_calculations = 0  # Used to show the order of calculation

    def __del__(self):
        self.save_graph(show_graph=True)
        print("=====" * 5, "TERMINATE", "=====" * 5)

    def add_node(self, step, cost):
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

        self.graph.add_node(node_id, calc_step=self.count_calculations)
        self.graph.add_edge(self.prev_node, node_id, weight=cost)
        self.dict_nodes[f"{step}"].append(node_id)
        self.list_nodes.append(node_id)

        self.prev_node = node_id
        self.prev_step = step
        self.count_calculations += 1

    def save_graph(self, save_path=config.ConnCompGraph_SavePath, show_graph=True):
        """
        Draws nodes, edges, and labels belonging to self.graph
        :param save_path: (String): path to where the drawn graph will be saved
        :param show_graph: (bool): Selector if a matplotlib graph should be created/shown
        :return:
        """
        save_path = save_path + "costGraph" + self.current_time + "_" + str(self.num_created) + ".png"
        self.num_created += 1  # increase iterator

        self.pos = nx.bfs_layout(self.graph, "0")  # layout determinator
        nx.draw_networkx_nodes(self.graph, self.pos, self.list_nodes, node_color="teal")

        # 3. If you want, add labels to the nodes
        labels = {}
        for node_name in self.list_nodes:
            labels[str(node_name)] = str(node_name)
        nx.draw_networkx_labels(self.graph, self.pos, labels, font_size=7)

        self.add_weight_labels()
        self.add_node_labels()

        plt.suptitle(config.ConnCompGraph_GraphTitle)

        plt.tight_layout()
        plt.draw()
        plt.savefig(save_path)
        if show_graph:
            plt.show()

    def add_weight_labels(self):
        """
        Viasualizes edge weights on the graph. By adding weight as edge label and changing the edge thickness.
        Code addapted from: https://qxf2.com/blog/drawing-weighted-graphs-with-networkx/
        :return: None
        """
        all_weights = []
        # 4 a. Iterate through the graph nodes to gather all the weights
        for node1, node2, data in self.graph.edges(data=True):
            all_weights.append(data["weight"])  # we'll use this when determining edge thickness

        # 4 b. Get unique weights
        unique_weights = list(set(all_weights))

        # 4 c. Plot the edges - one by one!
        for weight in unique_weights:
            # 4 d. Form a filtered list with just the weight you want to draw
            weighted_edges = [
                (node1, node2)
                for (node1, node2, edge_attr) in self.graph.edges(data=True)
                if edge_attr["weight"] == weight
            ]
            # 4 e. I think multiplying by [num_nodes/sum(all_weights)] makes the graphs edges look cleaner
            width = weight * len(self.list_nodes) * 3.0 / sum(all_weights)
            nx.draw_networkx_edges(self.graph, self.pos, edgelist=weighted_edges, width=width)

        # Formatting edge labels
        labels = nx.get_edge_attributes(self.graph, "weight")
        for lab in labels:
            labels[lab] = "{:.2f}".format(labels[lab])
        nx.draw_networkx_edge_labels(self.graph, self.pos, edge_labels=labels)

    def add_node_labels(self):
        node_label_pos = {n: (x + 0.0, y + 0.03) for n, (x, y) in self.pos.items()}
        node_labels = nx.get_node_attributes(self.graph, "calc_step")
        nx.draw_networkx_labels(self.graph, node_label_pos, labels=node_labels, font_size=8, font_color="orange")

    def graph_info(self):
        """
        Method to print useful information in the terminal
        :return: None
        """
        print("=====" * 5, "Graph infomation", "=====" * 5)
        print(f"\tNodes: {self.graph.nodes}")
        print(f"\tEdges: {self.graph.edges}")
        print(f"\tLabels: {nx.get_edge_attributes(self.graph, 'weight')}")


if __name__ == "__main__":
    # Create object
    vis = visualizer()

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
