import os
from pathlib import Path

import networkx as nx
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad.visualization.draw_params import MPDrawParams, ShapeParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_clcs.pycrccosy import CurvilinearCoordinateSystem
from matplotlib import pyplot as plt
from pyvis.network import Network

from cr_reach_flow.types import ReachGraph, ReachNode
from cr_reach_flow.visualization.scenario import convert_to_cartesian_polygons


class InteractiveVisualization:
    """
    Class for interactive visualization of reachability graphs.
    """

    scenario: Scenario
    planning_problem: PlanningProblem
    ccs: CurvilinearCoordinateSystem

    use_images: bool
    width: str
    height: str
    scale: float
    draggable: bool

    def __init__(
        self,
        scenario: Scenario,
        planning_problem: PlanningProblem,
        ccs: CurvilinearCoordinateSystem,
        *,
        use_images: bool = True,
        width: str = "100%",
        height: str = "1000px",
        scale: float = 5000,
        draggable: bool = True,
    ) -> None:
        """
        Create an interactive visualization object.

        :param scenario: The scenario to visualize.
        :param planning_problem: The planning problem to visualize.
        :param ccs: The curvilinear coordinate system used in the reachability computation.
        :param use_images: Whether to plot the reach set in each node or just use plain nodes.
        :param width: The width of the plot.
        :param height: The height of the plot.
        :param scale: The scale of the plot.
        :param draggable: Whether the nodes in the interactive visualization are draggable.
        """
        self.scenario = scenario
        self.planning_problem = planning_problem
        self.ccs = ccs

        self.use_images = use_images
        self.width = width
        self.height = height
        self.scale = scale
        self.draggable = draggable

    def draw_interactive_reach_graph(
        self, reach_graph: ReachGraph, output_path: Path = Path.cwd() / "output" / "interactive", show: bool = False
    ) -> None:
        """
        Show the reachability graph in an interactive plot.

        :param reach_graph: The reachability graph to plot.
        :param output_path: Path to the output directory.
        :param show: If true, the plot is directly shown in the browser, otherwise it is just saved to a file.
        """

        g = self._reachability_graph_to_networkx(reach_graph)
        pos = nx.multipartite_layout(g, subset_key="layer", scale=self.scale)
        n = Network(self.height, self.width, directed=True)

        # not using n.from_nx(g), because it requires the nodes to be strings or ints
        # for positioning of nodes: https://stackoverflow.com/a/74113567
        for node_id, time_step, node in g.nodes:
            try:
                aut_states = node.current_automaton_states
            except RuntimeError as e:
                if e.args and "not present" in e.args[0]:
                    aut_states = None
                else:
                    raise e
            group = frozenset(aut_states).__hash__() if aut_states is not None else None
            title = (
                f"Lon: [{node.set.p_lon_min:.4f}; {node.set.p_lon_max:.4f}] "
                + f"Lat: [{node.set.p_lat_min:.4f}; {node.set.p_lat_max:.4f}]"
            )
            pos_key = (node_id, time_step, node)
            shared_options = {
                "x": pos[pos_key][0],
                "y": -pos[pos_key][1],
                "size": 100,
                "physics": False,
                "title": title,
                "group": group,
            }
            if self.use_images:
                image_path = self._plot_reach_node(node, output_path, time_step, node_id)
                n.add_node(node_id, shape="image", image=str(image_path), **shared_options)
            else:
                n.add_node(node_id, **shared_options)

        for src, dst in g.edges():
            n.add_edge(src[0], dst[0], width=2, physics=False)

        n.toggle_physics(False)
        n.toggle_drag_nodes(self.draggable)

        # need to change workdir so that pyvis puts its libraries in the right place
        prev_dir = Path.cwd()
        os.chdir(output_path)
        if show:
            n.show("reach_graph.html")
        else:
            n.save_graph("reach_graph.html")
        os.chdir(prev_dir)

    def _plot_reach_node(self, reach_node: ReachNode, output_path: Path, time_step: int, node_id: int) -> Path:
        """
        Plot the scenario with a single reach node.

        :param reach_node: The reach node to plot.
        :param output_path: Path to the output directory.
        :param time_step: The time step to plot.
        :param node_id: The ID of the reach node.
        :return: Path to the image relative to output_path.
        """
        relative_figure_path = Path("img")
        absolute_figure_path = output_path / relative_figure_path
        absolute_figure_path.mkdir(parents=True, exist_ok=True)

        draw_params = MPDrawParams()
        draw_params.time_begin = time_step
        rnd = MPRenderer(draw_params=draw_params)

        self.scenario.draw(rnd)
        self.planning_problem.draw(rnd)

        reach_set_params = ShapeParams(facecolor="deepskyblue", edgecolor="black")
        drivable_area = reach_node.set.position_rectangle.bounds
        cart_polygons = convert_to_cartesian_polygons(drivable_area, self.ccs, split_wrt_angle=True)
        for polygon in cart_polygons:
            polygon.draw(rnd, reach_set_params)

        # settings and adjustments
        rnd.render()
        plt.axis("off")
        plt.margins(0, 0)

        filename = f"reach_node_{node_id:010d}.svg"
        plt.savefig(absolute_figure_path / filename, format="svg", bbox_inches="tight", transparent=True)
        plt.close()
        return relative_figure_path / filename

    @staticmethod
    def _reachability_graph_to_networkx(reach_graph: ReachGraph) -> nx.Graph:
        """
        Convert the reachability graph to a networkx graph.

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
