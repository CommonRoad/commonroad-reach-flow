import matplotlib.pyplot as plt
import networkx as nx


class visualizer:
    graph: nx.Graph

    def __init__(self):
        self.graph = nx.MultiDiGraph()
        self.pos = nx.circular_layout(self.graph)  # layout determinator
        self.prev_node = "init"
        self.prev_step = 0
        self.list_nodes = [self.prev_node]  # init with first node
        self.dict_nodes = {}

        self.graph.add_node(self.prev_node)  # might be unecessary

    def add_node(self, step, cost):
        if str(step) not in self.dict_nodes.keys():
            self.dict_nodes[f"{step}"] = []

        node_id = f"{step}_{len(self.dict_nodes[f'{step}'])}"

        if step != self.prev_step + 1 and self.prev_step != 0:
            try:
                self.prev_node = self.dict_nodes[f"{step - 1}"][-1]
            except KeyError:  # assuming this is due to init (otherwise prev timesteps should always exist)
                self.prev_node = "init"
            pass

        elif step != self.prev_step + 1 and self.prev_step == 0:  # initial condition
            # self.prev_node = "init"  # OBS: might break here
            pass
        else:
            pass

        self.graph.add_node(node_id)
        self.graph.add_edge(self.prev_node, node_id, weight=cost)
        self.dict_nodes[f"{step}"].append(node_id)
        self.list_nodes.append(node_id)
        self.prev_node = node_id
        self.prev_step = step

    def save_graph(self):
        self.pos = nx.circular_layout(self.graph)  # layout determinator
        nx.draw_networkx_nodes(self.graph, self.pos, self.list_nodes, node_color="green")

        # 3. If you want, add labels to the nodes
        labels = {}
        for node_name in self.list_nodes:
            labels[str(node_name)] = str(node_name)
        nx.draw_networkx_labels(self.graph, self.pos, labels, font_size=16)

        self.show_weight_on_graph()

        labels = nx.get_edge_attributes(self.graph, "weight")
        print(labels)
        # nx.draw(self.graph, with_labels=True)
        nx.draw_networkx_edge_labels(self.graph, self.pos, edge_labels=labels)
        plt.draw()
        plt.savefig("data/test.png")
        plt.show()

    def show_weight_on_graph(self):
        all_weights = []
        # 4 a. Iterate through the graph nodes to gather all the weights
        for node1, node2, data in self.graph.edges(data=True):
            all_weights.append(data["weight"])  # we'll use this when determining edge thickness

        # 4 b. Get unique weights
        unique_weights = list(set(all_weights))
        print(unique_weights)

        # 4 c. Plot the edges - one by one!
        for weight in unique_weights:
            # 4 d. Form a filtered list with just the weight you want to draw
            weighted_edges = [
                (node1, node2)
                for (node1, node2, edge_attr) in self.graph.edges(data=True)
                if edge_attr["weight"] == weight
            ]
            print(f"##### {weighted_edges}")
            # 4 e. I think multiplying by [num_nodes/sum(all_weights)] makes the graphs edges look cleaner
            width = weight * len(self.list_nodes) * 3.0 / sum(all_weights)
            nx.draw_networkx_edges(self.graph, self.pos, edgelist=weighted_edges, width=width)

    def graph_info(self):
        """
        Method to print useful information in the terminal
        :return: None
        """
        print("=====" * 2, "Graph infomation", "=====" * 2)
        print(f"\tNodes: {self.graph.nodes}")
        print(f"\tEdges: {self.graph.edges}")


if __name__ == "__main__":
    vis = visualizer()

    vis.add_node(11, 5.0)
    vis.add_node(11, 5)
    vis.add_node(12, 5)
    vis.add_node(13, 1.66)
    vis.add_node(11, 2.5)
    vis.add_node(13, 1.66)

    vis.graph_info()
    # print(vis.dict_nodes)
    # print(vis.dict_nodes.keys())
    # print(vis.list_nodes)

    vis.save_graph()
